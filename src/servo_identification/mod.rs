//! Automatic per-joint servo identification (phase 1: action, capture audit, off-thread fit,
//! validated `jog_lag` preview, and `ARMD_MOCK_SERVO_MODEL` export).

pub mod admission;
pub mod capture;
pub mod executor;
pub mod fit;
pub mod preview;
pub mod types;

pub use admission::{prepare_from_snapshot, IdentifyPlan};
pub use capture::{
    audit_capture, audit_capture_with_max_rx_age, slice_segment_samples, AxisCaptureStats,
    CaptureAudit, DEFAULT_CAPTURE_MAX_RX_AGE_S,
};
pub use executor::begin_identify_executor_ws;
pub use fit::{estimate_encoder_quantum, fit_joint, simulate_segment_response, JointFitInput};
pub use preview::{build_report_and_preview, ProposalIdentity};
pub use types::{
    IdentifyServoRequest, JointFitResult, JointIdStatus, MockServoModelExport, ProposalBinding,
    SegmentKind, ServoIdProposalStore, ServoIdentificationProposal, ServoIdentificationReport,
    TrialSegment, CODE_FEEDBACK_CAPTURE_INCOMPLETE, CODE_INSUFFICIENT_EXCITATION,
    CODE_NON_REPEATABLE, CODE_POOR_FIT, CODE_UNIDENTIFIABLE_DELAY, DAMIAO_DEFAULT_SPEED_SCALE,
    DEFAULT_SETTLE_S, DEFAULT_STEP_AMPLITUDE_RAD, DEFAULT_STEP_REPEATS, MAX_FIT_DELAY_TICKS,
    MAX_SPEED_SCALE, MAX_STEP_AMPLITUDE_RAD, MAX_STEP_REPEATS, MIN_SETTLE_S, MIN_SPEED_SCALE,
    MIN_STEP_AMPLITUDE_RAD, OFF_AXIS_MOTION_LIMIT_RAD, PATH, PROPOSAL_TTL_S,
    RAMP_SUSTAINED_MIN_SAMPLES, REPEATABILITY_TAU_MAX_SPREAD,
};
