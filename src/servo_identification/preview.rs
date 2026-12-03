//! Preview projection: proposed `jog_lag` block, lag validation, derived caps, and
//! `ARMD_MOCK_SERVO_MODEL` export bound to boot/profile/calibration revisions.

use crate::jog::lag::{
    JogLagPolicy, ResolvedJogLag, DEFAULT_FEEDBACK_SCHEDULING_AGE_S, FEETECH_SERVED_PERIOD_S,
};
use crate::model::ArmConfig;
use crate::supervisor::mock_servo::{MockServoModel, MAX_DELAY_TICKS};

use super::capture::CaptureAudit;
use super::types::{
    unix_now_s, JointFitResult, JointIdStatus, MockServoModelExport, ProposalBinding,
    ServoIdentificationProposal, ServoIdentificationReport, PROPOSAL_TTL_S,
};

/// Metadata used to bind an expiring proposal to boot, device/profile, and revisions.
#[derive(Debug, Clone)]
pub struct ProposalIdentity {
    pub boot_id: u64,
    pub profile_id: Option<String>,
    pub follower: String,
    pub calibration_revision: u64,
    pub profile_revision: u64,
}

fn round_4(v: f64) -> f64 {
    (v * 10_000.0).round() / 10_000.0
}

fn round_6(v: f64) -> f64 {
    (v * 1_000_000.0).round() / 1_000_000.0
}

/// Build the full identification report and, when healthy and validated, an expiring preview
/// proposal containing both `jog_lag` (validated through the existing lag validator) and the
/// exact `ARMD_MOCK_SERVO_MODEL` JSON export.
pub fn build_report_and_preview(
    config: &ArmConfig,
    identity: &ProposalIdentity,
    tick_period_s: f64,
    audit: &CaptureAudit,
    joints: Vec<JointFitResult>,
    complete: bool,
    abort_reason: Option<String>,
) -> ServoIdentificationReport {
    let mut report = ServoIdentificationReport {
        complete,
        abort_reason,
        capture_complete: audit.capture_complete,
        dropped_samples: audit.dropped_samples,
        coalesced_axes: audit.coalesced_axes.clone(),
        tick_period_s,
        joints,
        lag_validation_error: None,
        proposal: None,
    };

    // An aborted, incomplete, or refused run produces diagnostics only.
    if !report.complete
        || !report.capture_complete
        || report.joints.is_empty()
        || report
            .joints
            .iter()
            .any(|j| j.status != JointIdStatus::Identified)
    {
        return report;
    }

    let arm_dof = config.arm_dof();
    if arm_dof == 0 {
        return report;
    }

    let is_feetech = config.feetech.is_some();
    let served_period_s = if is_feetech {
        tick_period_s.max(FEETECH_SERVED_PERIOD_S)
    } else {
        tick_period_s
    };

    // Start from existing resolved lag policy for any untested axes in a partial-axis run.
    let existing = ResolvedJogLag::from_config(config, served_period_s).ok();
    let mut tau_s = vec![0.0; arm_dof];
    let mut dead_band_rad = vec![0.0; arm_dof];
    let mut stick_rad = vec![0.0; arm_dof];
    let mut delay_ticks = vec![0usize; arm_dof];
    let mut feedback_hold_ticks = vec![1u32; arm_dof];
    let mut quant_rad = vec![0.0; arm_dof];
    let mut tested_mask = vec![false; arm_dof];

    if let Some(ex) = &existing {
        for j in 0..arm_dof {
            tau_s[j] = ex.tau_s.get(j).copied().unwrap_or(0.0);
            dead_band_rad[j] = ex.dead_band_rad.get(j).copied().unwrap_or(0.0);
            stick_rad[j] = dead_band_rad[j];
        }
    }

    let mut worst_delay_s: f64 = 0.0;
    let mut worst_fb_period_s: f64 = served_period_s;

    for jr in &report.joints {
        let j = jr.joint_index;
        if j >= arm_dof {
            continue;
        }
        tested_mask[j] = true;
        let tau = round_4(jr.tau_s.unwrap_or(0.0).max(0.0));
        let db = round_6(jr.dead_band_rad.unwrap_or(0.0).max(0.0));
        let st = round_6(jr.break_away_rad.unwrap_or(db).max(db));
        let dticks = jr.delay_ticks.unwrap_or(0).min(MAX_DELAY_TICKS);
        let hold = jr.feedback_hold_ticks.unwrap_or(1).max(1);
        let quant = round_6(jr.encoder_quantum_rad.unwrap_or(0.0).max(0.0));

        tau_s[j] = tau;
        dead_band_rad[j] = db;
        stick_rad[j] = st;
        delay_ticks[j] = dticks;
        feedback_hold_ticks[j] = hold;
        quant_rad[j] = quant;

        let d_s = jr.delay_s.unwrap_or(0.0).max(0.0);
        let fb_p95 = jr.feedback_period_p95_s.unwrap_or(served_period_s);
        worst_delay_s = worst_delay_s.max(d_s);
        worst_fb_period_s = worst_fb_period_s.max(fb_p95);
    }

    let partial_axes = tested_mask.iter().any(|&t| !t);

    // Conservative scalar feedback_age_s counting the served period ONCE:
    // `derive_joint_lag_cap_noalloc` adds `+ period_s` in the denominator, so only excess
    // feedback period above `served_period_s` plus worst-axis command delay and scheduling age
    // goes into `feedback_age_s`.
    let extra_fb_period_s = (worst_fb_period_s - served_period_s).max(0.0);
    let feedback_age_s = round_4(worst_delay_s + extra_fb_period_s + DEFAULT_FEEDBACK_SCHEDULING_AGE_S);

    let proposed_lag = JogLagPolicy {
        tau_s: tau_s.clone(),
        dead_band_rad: Some(dead_band_rad.clone()),
        feedback_age_s: Some(feedback_age_s),
    };

    // Pass proposed `jog_lag` through the existing lag validator on a cloned config.
    if let Err(err) = proposed_lag.validate(arm_dof, config.servo_max_lead_rad) {
        report.lag_validation_error = Some(err);
        return report;
    }
    let mut candidate_cfg = config.clone();
    candidate_cfg.jog_lag = Some(Box::new(proposed_lag.clone()));
    if let Err(err) = crate::jog::lag::validate_config(&candidate_cfg) {
        report.lag_validation_error = Some(err);
        return report;
    }
    let derived_caps = match ResolvedJogLag::from_config(&candidate_cfg, served_period_s) {
        Ok(caps) => caps,
        Err(err) => {
            report.lag_validation_error = Some(err);
            return report;
        }
    };

    let mock_export = MockServoModelExport {
        tau_s,
        delay_ticks,
        dead_band_rad,
        stick_rad,
        feedback_hold_ticks,
        quant_rad,
    };

    // Self-verify that the exported JSON parses cleanly through `MockServoModel::parse`.
    let zeros = vec![0.0f32; arm_dof];
    match serde_json::to_string(&mock_export) {
        Ok(raw) => {
            if let Err(err) = MockServoModel::parse(&raw, arm_dof, &zeros) {
                report.lag_validation_error = Some(format!("mock_servo_model export invalid: {err}"));
                return report;
            }
        }
        Err(err) => {
            report.lag_validation_error = Some(format!("mock_servo_model serialize failed: {err}"));
            return report;
        }
    }

    let now_s = unix_now_s();
    let binding = ProposalBinding {
        proposal_id: crate::recording::new_ulid(),
        boot_id: identity.boot_id,
        profile_id: identity.profile_id.clone(),
        follower: identity.follower.clone(),
        calibration_revision: identity.calibration_revision,
        profile_revision: identity.profile_revision,
        created_at_unix_s: now_s,
        expires_at_unix_s: now_s.saturating_add(PROPOSAL_TTL_S),
    };

    let rounding_notes = format!(
        "delay_ticks and feedback_hold_ticks are rounded to integer control ticks at tick_period_s={tick_period_s:.4} s ({:.1} Hz); tau_s and feedback_age_s rounded to 0.1 ms; thresholds/quant_rad rounded to 1e-6 rad.",
        1.0 / tick_period_s.max(1e-6),
    );

    report.proposal = Some(ServoIdentificationProposal {
        binding,
        jog_lag: proposed_lag,
        derived_caps,
        mock_servo_model: mock_export,
        tick_period_s,
        rounding_notes,
        partial_axes,
    });
    report
}
