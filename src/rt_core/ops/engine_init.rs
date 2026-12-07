use super::{
    target_mailbox, ArmId, BootId, Broker, Capacities, PlanSlot, ReleaseEngine, StopRequests,
    TargetWriter, RX_FRAME_BUDGET,
};

impl ReleaseEngine {
    /// Creates an engine with its broker, target writer, and authorized-stop handle.
    pub fn new(
        boot: BootId,
        caps: Capacities,
    ) -> (Self, Broker<PlanSlot>, TargetWriter, StopRequests) {
        Self::new_with_stop_gen(boot, caps, 0)
    }

    /// Creates an engine with [`StopRequests`] seeded at `initial_stop_gen` (both `generation`
    /// and `applied`) so legacy-to-RT handover keeps `stop_generation` monotonic.
    pub fn new_with_stop_gen(
        boot: BootId,
        caps: Capacities,
        initial_stop_gen: u64,
    ) -> (Self, Broker<PlanSlot>, TargetWriter, StopRequests) {
        let (broker, intake) =
            crate::rt_core::broker::channel(ArmId::LOCAL, boot, caps, PlanSlot::default);
        let (tw, tr) = target_mailbox();
        let stop = StopRequests::new_at(initial_stop_gen);
        (
            Self {
                intake,
                targets: tr,
                stop: stop.clone(),
                urgent_stops: None,
                urgent_replies_flushed: false,
                conn_lifecycle: None,
                lifecycle_replies_flushed: false,
                eviction_tx: None,
                servo_close_tx: None,
                servo_closes_flushed: false,
                active: None,
                transition: None,
                releases: 0,
                release_budget: None,
                next_release_schedule: None,
                rx_budget_limit: RX_FRAME_BUDGET,
                tx_budget_limit: None,
                hook: None,
            },
            broker,
            tw,
            stop,
        )
    }
}
