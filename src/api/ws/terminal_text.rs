use crate::model::{ArmObservation, HolderLabel};
use crate::motion::ActionStatus;
use crate::rt_core::broker::Outcome;
use crate::rt_core::reply_router::WsWireAckTracker;
use crate::supervisor::ArmSupervisor;

/// Both ordinary telemetry and lag resync pass through the socket's visibility gate.
pub(super) fn prepare_telemetry(
    supervisor: &ArmSupervisor,
    tracker: &WsWireAckTracker,
    obs: &mut ArmObservation,
) {
    tracker.redact_obs(obs);
    for action in [&mut obs.action, &mut obs.previous_action]
        .into_iter()
        .flatten()
    {
        supervisor.complete_terminal_text_off_rt(action);
    }
}

/// Only used when the owner has no captured terminal. The caller replaces both slots.
pub(super) fn owner_fallback(
    supervisor: &ArmSupervisor,
    obs: &mut ArmObservation,
    id: u64,
    outcome: Outcome,
) -> ActionStatus {
    for slot in [&mut obs.action, &mut obs.previous_action] {
        if let Some(mut action) = slot.take_if(|a| a.id == id && !a.is_running()) {
            supervisor.complete_terminal_text_off_rt(&mut action);
            return action;
        }
    }
    let mut status = ActionStatus::blank();
    status.id = id;
    status.state = HolderLabel::new(match outcome {
        Outcome::Completed => "done",
        Outcome::Cancelled(_) | Outcome::Superseded | Outcome::Stopped => "cancelled",
        Outcome::Failed(_) => "failed",
    });
    status.code = match outcome {
        Outcome::Completed => None,
        Outcome::Cancelled(code) | Outcome::Failed(code) => Some(HolderLabel::new(code)),
        Outcome::Superseded => Some(HolderLabel::new("SUPERSEDED")),
        Outcome::Stopped => Some(HolderLabel::new("STOPPED")),
    };
    status.progress = if matches!(outcome, Outcome::Completed) {
        1.0
    } else {
        0.0
    };
    status.finished_at = Some(obs.timestamp);
    status
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::ArmConfig;

    fn terminal(id: u64, prefix: &str) -> ActionStatus {
        let mut action = ActionStatus::blank();
        action.id = id;
        action.state = HolderLabel::new("failed");
        action.message = Some(prefix.to_owned());
        action.durability_warning = Some(prefix.to_owned());
        action
    }

    #[tokio::test]
    async fn telemetry_masks_before_restoring_both_slots_and_utf8_boundaries() {
        let sup = ArmSupervisor::new(ArmConfig::rebot_dm());
        let channel = sup.inner().read().await.terminal_capture_channel().unwrap();
        let tracker = WsWireAckTracker::new();
        let mut obs = sup.get_observation().await;
        let prefix = "a".repeat(253);
        let message = format!("{prefix}🦀message");
        let warning = format!("{prefix}🦀warning");
        channel.mirror_action_message(8, &message);
        channel.mirror_action_durability_warning(7, &warning);
        obs.action = Some(terminal(8, &prefix));
        obs.previous_action = Some(terminal(7, &prefix));
        let mut masked = obs.clone();
        tracker.mark_ack_queued_for_wire(8);
        tracker.mark_ack_queued_for_wire(7);
        prepare_telemetry(&sup, &tracker, &mut masked);
        assert!(masked.action.is_none() && masked.previous_action.is_none());

        tracker.mark_wire_ack_written(8);
        tracker.mark_wire_ack_written(7);
        prepare_telemetry(&sup, &tracker, &mut obs);
        let current = obs.action.unwrap();
        let previous = obs.previous_action.unwrap();
        assert_eq!(current.message.as_ref(), Some(&message));
        assert_eq!(current.durability_warning.as_ref(), Some(&prefix));
        assert_eq!(previous.message.as_ref(), Some(&prefix));
        assert_eq!(previous.durability_warning.as_ref(), Some(&warning));
    }

    #[tokio::test]
    async fn cleared_changed_short_running_and_wrong_id_fields_stay_unchanged() {
        let sup = ArmSupervisor::new(ArmConfig::rebot_dm());
        let channel = sup.inner().read().await.terminal_capture_channel().unwrap();
        let prefix = "z".repeat(256);
        let full = format!("{prefix}original");
        channel.mirror_action_message(9, &full);
        channel.mirror_action_durability_warning(9, &full);
        let mut running = terminal(9, &prefix);
        running.state = HolderLabel::new("running");
        for mut action in [
            running,
            terminal(0, &prefix),
            terminal(10, &prefix),
            terminal(9, ""),
            terminal(9, &prefix[..255]),
            terminal(9, &"x".repeat(256)),
            terminal(9, &format!("{prefix}replacement")),
        ] {
            let before = action.message.clone();
            sup.complete_terminal_text_off_rt(&mut action);
            assert_eq!(action.message, before);
            assert_eq!(action.durability_warning, before);
        }
        let mut cleared = terminal(9, &prefix);
        cleared.durability_warning = None;
        sup.complete_terminal_text_off_rt(&mut cleared);
        assert_eq!(cleared.message.as_ref(), Some(&full));
        assert_eq!(cleared.durability_warning, None);
    }

    #[tokio::test]
    async fn owner_fallback_recovers_only_matching_terminal_and_keeps_synthetic_empty() {
        let sup = ArmSupervisor::new(ArmConfig::rebot_dm());
        let channel = sup.inner().read().await.terminal_capture_channel().unwrap();
        let prefix = "z".repeat(256);
        let warning = format!("{prefix}tail");
        channel.mirror_action_durability_warning(8, &warning);
        let mut obs = sup.get_observation().await;
        obs.action = Some(terminal(9, &prefix));
        obs.previous_action = Some(terminal(8, &prefix));
        let status = owner_fallback(&sup, &mut obs, 8, Outcome::Stopped);
        assert_eq!(status.id, 8);
        assert_eq!(status.state.as_str(), "failed");
        assert_eq!(status.durability_warning.as_ref(), Some(&warning));
        let synthetic = owner_fallback(&sup, &mut obs, 8, Outcome::Stopped);
        assert_eq!(synthetic.id, 8);
        assert_eq!(synthetic.state.as_str(), "cancelled");
        assert_eq!(synthetic.code.unwrap().as_str(), "STOPPED");
        assert_eq!(synthetic.finished_at, Some(obs.timestamp));
        assert_eq!(synthetic.durability_warning, None);
    }
}
