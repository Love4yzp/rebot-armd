//! Decision record of the last scheduled (rest-qualified) Feetech shutdown.
//!
//! The RT owner writes fixed atomic words (no allocation, no lock); armd formats and logs the
//! record off-RT when a shutdown is refused. One record per process: the last shutdown
//! attempt of the (single) Feetech arm. Words of one attempt can tear against a concurrent
//! writer; the reader runs after the refusal, when the owner no longer updates the attempt.

use std::sync::atomic::{AtomicU32, Ordering::Relaxed};
use std::time::Instant;

use crate::driver::RestEnvelopeViolation;

pub(super) const SEQ: usize = 0;
pub(super) const ADMISSION: usize = 1;
pub(super) const EXPECTED_LEASE: usize = 2;
pub(super) const LEASE_CURRENT: usize = 3;
pub(super) const DEADLINE_US: usize = 4;
pub(super) const SERVICES: usize = 5;
pub(super) const SLOT_MISSES: usize = 6;
pub(super) const HOLD_SKIPS: usize = 7;
pub(super) const ROUNDS_OK: usize = 8;
pub(super) const ROUNDS_INCOMPLETE: usize = 9;
pub(super) const MAX_ROUNDS: usize = 10;
pub(super) const GATE: usize = 11;
const VIOL_A: usize = 12;
const VIOL_B: usize = 13;
const VIOL_C: usize = 14;
pub(super) const EXPIRY_MISSING: usize = 15;
pub(super) const WRITE_ATTEMPTS: usize = 16;
pub(super) const WRITE_RESULT: usize = 17;
pub(super) const WRITE_US: usize = 18;
pub(super) const FENCE_BITS: usize = 19;
pub(super) const END_REASON: usize = 20;
pub(super) const END_US: usize = 21;
pub(crate) const EXEC_END: usize = 22;
pub(super) const LAST_SERVICE_US: usize = 23;
pub(super) const PROOF_READS: usize = 24;
pub(crate) const SUP_ADMISSION: usize = 25;
pub(crate) const EXEC_END_US: usize = 26;
const AXES: usize = 32;
const AXIS_WORDS: usize = 14;
const MAX_AXES: usize = 6;
const WORDS: usize = AXES + AXIS_WORDS * MAX_AXES;

// Per-axis word offsets.
pub(super) const A_POS: usize = 0;
pub(super) const A_REST: usize = 1;
pub(super) const A_TOL: usize = 2;
pub(super) const A_VEL: usize = 3;
pub(super) const A_VMAX: usize = 4;
pub(super) const A_LOAD: usize = 5;
pub(super) const A_VERDICT: usize = 6;
pub(super) const A_STATUS: usize = 7;
pub(super) const A_TORQUE: usize = 8;
pub(super) const A_READS: usize = 9;
pub(super) const A_PROOF_AGE_US: usize = 10;
pub(super) const A_REST_FULL: usize = 11;
pub(super) const A_GOAL_STEPS: usize = 12;
pub(super) const A_PRESENT_STEPS: usize = 13;

#[allow(clippy::declare_interior_mutable_const)]
const ZERO: AtomicU32 = AtomicU32::new(0);
static RECORD: [AtomicU32; WORDS] = [ZERO; WORDS];

pub(crate) fn set(word: usize, value: u32) {
    RECORD[word].store(value, Relaxed);
}

pub(super) fn add(word: usize) {
    RECORD[word].fetch_add(1, Relaxed);
}

pub(super) fn set_f(word: usize, value: f32) {
    set(word, value.to_bits());
}

pub(super) fn set_axis(axis: usize, word: usize, value: u32) {
    if axis < MAX_AXES {
        set(AXES + axis * AXIS_WORDS + word, value);
    }
}

pub(super) fn set_axis_f(axis: usize, word: usize, value: f32) {
    set_axis(axis, word, value.to_bits());
}

pub(crate) fn micros(since: Option<Instant>, now: Instant) -> u32 {
    since.map_or(u32::MAX, |t0| {
        u32::try_from(now.saturating_duration_since(t0).as_micros()).unwrap_or(u32::MAX)
    })
}

/// Starts a new record; earlier words are cleared.
pub(super) fn start() {
    let seq = RECORD[SEQ].load(Relaxed).wrapping_add(1);
    for word in &RECORD {
        word.store(0, Relaxed);
    }
    set(SEQ, seq);
}

/// Violation code (and the joint and values it carries) for the record.
pub(super) fn violation_code(violation: Option<RestEnvelopeViolation>) -> (u32, u32, [f32; 3]) {
    use RestEnvelopeViolation::*;
    match violation {
        None => (0, 0, [0.0; 3]),
        Some(NoRestingPoseConfigured) => (1, 0, [0.0; 3]),
        Some(InvalidOrMissingFeedback) => (2, 0, [0.0; 3]),
        Some(MissingVelocityFeedback) => (3, 0, [0.0; 3]),
        Some(MissingTorqueFeedback) => (4, 0, [0.0; 3]),
        Some(MissingLoadFeedback) => (5, 0, [0.0; 3]),
        Some(JointOutsideTolerance { joint, position, rest, tolerance }) => {
            (6, joint as u32, [position, rest, tolerance])
        }
        Some(TotalDeviationExceeded { total, max_total }) => (7, 0, [total, max_total, 0.0]),
        Some(JointMoving { joint, velocity, max_velocity }) => (8, joint as u32, [velocity, max_velocity, 0.0]),
        Some(SupportTorqueExceeded { joint, torque, max_torque }) => (9, joint as u32, [torque, max_torque, 0.0]),
        Some(SupportLoadExceeded { joint, load, max_load }) => (10, joint as u32, [load, max_load, 0.0]),
    }
}

pub(super) fn set_gate(status: u32, violation: Option<RestEnvelopeViolation>) {
    let (code, joint, values) = violation_code(violation);
    set(GATE, (status + 1) | (code << 8) | (joint << 16));
    set_f(VIOL_A, values[0]);
    set_f(VIOL_B, values[1]);
    set_f(VIOL_C, values[2]);
}

fn get(word: usize) -> u32 {
    RECORD[word].load(Relaxed)
}

fn get_f(word: usize) -> f32 {
    f32::from_bits(get(word))
}

const VIOLATIONS: [&str; 11] = [
    "none", "no_rest_pose", "invalid_feedback", "no_velocity", "no_torque", "no_load",
    "outside_tolerance", "total_deviation", "moving", "support_torque", "support_load",
];
const ADMISSIONS: [&str; 8] = [
    "not_started", "accepted", "schedule_off", "not_six_servos", "no_rest_envelope",
    "transition_pending", "relock_pending", "fence_not_live",
];
const SUP_ADMISSIONS: [&str; 10] = [
    "not_started", "accepted", "disable_pending", "transition_pending", "gravity_comp",
    "urgent_stop_unapplied", "safe_hold", "internal_fault_fence", "lease_fenced", "no_driver_or_cutoff",
];
const ENDS: [&str; 10] = [
    "running", "fence_not_live", "adverse_status", "refused_non_rest", "no_envelope",
    "expired", "proof_confirmed", "proof_unconfirmed", "mixed_hold_restored", "proof_error",
];
const EXEC_ENDS: [&str; 5] = ["running", "interrupted", "work_expired", "driver_done", "deadline"];
const WRITES: [&str; 4] = ["none", "slot_refused", "proven", "unproven"];
const GATES: [&str; 4] = ["none", "confirmed", "pending", "refused"];

fn name(table: &[&'static str], code: u32) -> &'static str {
    table.get(code as usize).copied().unwrap_or("?")
}

fn us(value: u32) -> String {
    if value == u32::MAX { "-".into() } else { format!("{:.1}ms", f64::from(value) / 1000.0) }
}

/// Formats the last record, or None when no scheduled shutdown has started in this process.
pub fn report() -> Option<String> {
    use std::fmt::Write;
    if get(SEQ) == 0 && get(SUP_ADMISSION) == 0 {
        return None;
    }
    let gate = get(GATE);
    let fence = get(FENCE_BITS);
    let mut out = String::new();
    let _ = write!(
        out,
        "Feetech shutdown record #{}: supervisor={} driver_admission={} lease expected={} current={} \
         deadline={} | services={} last_service={} slot_misses={} hold_skips={} | rounds ok={} \
         incomplete={} max={} expiry_missing={} gate={} violation={} joint={} values=({:.4},{:.4},{:.4}) \
         | write attempts={} result={} at={} | proof_reads={} | fence estop_unlatched={} gate_pending={} \
         stop_stamp_changed={} lease_fenced={} deadline_passed={} no_gate={} | end={} at={} executor_end={} left_to_deadline={}",
        get(SEQ),
        name(&SUP_ADMISSIONS, get(SUP_ADMISSION)),
        name(&ADMISSIONS, get(ADMISSION)),
        get(EXPECTED_LEASE),
        get(LEASE_CURRENT),
        us(get(DEADLINE_US)),
        get(SERVICES),
        us(get(LAST_SERVICE_US)),
        get(SLOT_MISSES),
        get(HOLD_SKIPS),
        get(ROUNDS_OK),
        get(ROUNDS_INCOMPLETE),
        get(MAX_ROUNDS),
        get(EXPIRY_MISSING),
        name(&GATES, gate & 0xff),
        name(&VIOLATIONS, (gate >> 8) & 0xff),
        gate >> 16,
        get_f(VIOL_A),
        get_f(VIOL_B),
        get_f(VIOL_C),
        get(WRITE_ATTEMPTS),
        name(&WRITES, get(WRITE_RESULT)),
        us(get(WRITE_US)),
        get(PROOF_READS),
        fence & 1 != 0,
        fence & 2 != 0,
        fence & 4 != 0,
        fence & 8 != 0,
        fence & 16 != 0,
        fence & 32 != 0,
        name(&ENDS, get(END_REASON)),
        us(get(END_US)),
        name(&EXEC_ENDS, get(EXEC_END)),
        us(get(EXEC_END_US)),
    );
    for axis in 0..MAX_AXES {
        let w = |o| get(AXES + axis * AXIS_WORDS + o);
        let f = |o| f32::from_bits(w(o));
        let torque = match w(A_TORQUE) { 0 => "unknown", 1 => "off", 2 => "on", _ => "?" };
        let _ = write!(
            out,
            " | axis{axis}: pos={:.4} rest={:.4} tol={:.4} vel={:.4} vmax={:.4} load={:.3} verdict={} \
             status=0x{:02x} torque={torque} reads={} proof_age={} rest_sample={} goal_steps={} present_steps={}",
            f(A_POS), f(A_REST), f(A_TOL), f(A_VEL), f(A_VMAX), f(A_LOAD),
            name(&VIOLATIONS, w(A_VERDICT)), w(A_STATUS), w(A_READS), us(w(A_PROOF_AGE_US)),
            w(A_REST_FULL) != 0,
            if w(A_GOAL_STEPS) == u32::MAX { "-".to_string() } else { w(A_GOAL_STEPS).to_string() },
            w(A_PRESENT_STEPS) as i32,
        );
    }
    Some(out)
}
