//! WASM exports of the Cartesian & joint-rate jog (`kin_abi = 3`, design `wasm-jog-spec` §1.3).
//!
//! One model slot: `armd_jog_init` replaces it and invalidates the old handle. The IO block is
//! 64 `f64` owned by the slot (`armd_jog_io`), stable until free or re-init:
//!
//! | Index | In / out |
//! |---|---|
//! | `[0..8)` | in: reseed `q` (armd joint order) |
//! | `[8..16)` | in: `q_meas` |
//! | `[16..24)` | in: last echoed target |
//! | `[24..30)` | in: twist `[vx, vy, vz, wx, wy, wz]` (mode 0) or joint rates `[dq0..dq5]` (mode 1) |
//! | `30` / `31` / `32` | in: frame (mode 0: 0 base, 1 tool, 2 camera; mode 1: 0 base look cap, 2 view look cap), `dt_s`, `speed_scale` |
//! | `33` | in: flags, bit 0 reseed (cleared by the step that consumes it) |
//! | `34` | in: step mode (0 Cartesian, 1 joint-rate) |
//! | `[40..48)` | out: `q_target`; indices >= `arm_dof` are copied from `[0..8)` when finite |
//! | `[48..54)` | out: TCP xyz + rpy |
//! | `54` .. `58` | out: status, limited bits, applied scale, lag (rad), residual (m) |
//!
//! The functions below run natively too (parity tests); the `extern "C"` wrappers are wasm32-only.

use std::cell::RefCell;

use serde_json::{json, Value};

use crate::jog::step::{status, MODE_CARTESIAN, MODE_JOINT_RATE};
use crate::jog::{JogInput, JogModel, JogState, KinSnapshot, KIN_ABI};

/// Identity of the jog code (sources and ABI), equal in armd and in the WASM module built from
/// the same tree; computed by build.rs.
pub const BUILD_ID: &str = env!("ARMD_JOG_BUILD_ID");

pub const IO_LEN: usize = 64;
pub const IO_Q_RESEED: usize = 0;
pub const IO_Q_MEAS: usize = 8;
pub const IO_ECHO: usize = 16;
pub const IO_TWIST: usize = 24;
pub const IO_FRAME: usize = 30;
pub const IO_DT: usize = 31;
pub const IO_SPEED_SCALE: usize = 32;
pub const IO_FLAGS: usize = 33;
pub const IO_MODE: usize = 34;
pub const IO_Q_TARGET: usize = 40;
pub const IO_TCP: usize = 48;
pub const IO_STATUS: usize = 54;
pub const IO_LIMITED: usize = 55;
pub const IO_SCALE: usize = 56;
pub const IO_LAG: usize = 57;
pub const IO_RESIDUAL: usize = 58;
pub const FLAG_RESEED: u32 = 1;

struct Slot {
    handle: u32,
    model: JogModel,
    state: JogState,
    io: Box<[f64; IO_LEN]>,
}

thread_local! {
    static SLOT: RefCell<Option<Slot>> = const { RefCell::new(None) };
    static NEXT_HANDLE: std::cell::Cell<u32> = const { std::cell::Cell::new(1) };
}

fn err(code: &str, message: impl std::fmt::Display) -> String {
    json!({"ok": false, "code": code, "message": message.to_string()}).to_string()
}

/// `armd_jog_init`: the request is a `KinSnapshot`, or the `GET /api/v1/kinematics/model` body
/// (`{snapshot, model_rev, build_id, kin_abi}`).
pub fn init_json(request: &str) -> String {
    let v: Value = match serde_json::from_str(request) {
        Ok(v) => v,
        Err(e) => return err("INVALID_COMMAND", format_args!("snapshot JSON: {e}")),
    };
    let (snap_v, model_rev) = match v.get("snapshot") {
        Some(s) => (s.clone(), v.get("model_rev").cloned().unwrap_or(Value::Null)),
        None => (v, Value::Null),
    };
    let snap: KinSnapshot = match serde_json::from_value(snap_v) {
        Ok(s) => s,
        Err(e) => return err("INVALID_COMMAND", format_args!("snapshot: {e}")),
    };
    let model = match JogModel::from_snapshot(&snap) {
        Ok(m) => m,
        Err(e) => return err("INVALID_MODEL", e),
    };
    let handle = NEXT_HANDLE.with(|h| {
        let v = h.get();
        h.set(v.wrapping_add(1).max(1));
        v
    });
    SLOT.with(|s| *s.borrow_mut() = Some(Slot { handle, model, state: JogState::default(), io: Box::new([0.0; IO_LEN]) }));
    json!({"ok": true, "handle": handle, "build_id": BUILD_ID, "kin_abi": KIN_ABI, "model_rev": model_rev}).to_string()
}

fn with_slot<R>(handle: u32, f: impl FnOnce(&mut Slot) -> R) -> Option<R> {
    SLOT.with(|s| s.borrow_mut().as_mut().filter(|slot| slot.handle == handle).map(f))
}

/// `armd_jog_io`: pointer to the IO block, null for a stale handle.
pub fn io_ptr(handle: u32) -> *mut f64 {
    with_slot(handle, |s| s.io.as_mut_ptr()).unwrap_or(std::ptr::null_mut())
}

/// `armd_jog_step`: one step on the IO block; no allocation, no commit.
pub fn step(handle: u32) -> u32 {
    with_slot(handle, |s| {
        let io = &mut *s.io;
        let rd = |io: &[f64; IO_LEN], at: usize| -> [f64; 8] { std::array::from_fn(|i| io[at + i]) };
        let frame = io[IO_FRAME];
        let mode_f = io[IO_MODE];
        let mode = if (0.0..=255.0).contains(&mode_f) && mode_f.fract() == 0.0 { mode_f as u8 } else { u8::MAX };
        if (mode == MODE_CARTESIAN || mode == MODE_JOINT_RATE) && ((io[IO_FLAGS] as u32) & FLAG_RESEED != 0) {
            s.state.reseed(&s.model, &rd(io, IO_Q_RESEED));
            io[IO_FLAGS] = f64::from((io[IO_FLAGS] as u32) & !FLAG_RESEED);
        }
        let inp = JogInput {
            q_meas: rd(io, IO_Q_MEAS),
            echo: rd(io, IO_ECHO),
            twist: std::array::from_fn(|i| io[IO_TWIST + i]),
            frame: if (0.0..=255.0).contains(&frame) && frame.fract() == 0.0 { frame as u8 } else { u8::MAX },
            mode,
            dt_s: io[IO_DT],
            speed_scale: io[IO_SPEED_SCALE],
        };
        let out = s.state.step(&s.model, &inp);
        let n = s.model.arm_dof();
        for i in 0..8 {
            // past the arm joints: the reseed input (the jaw target), never a non-finite value
            let pass = io[IO_Q_RESEED + i];
            io[IO_Q_TARGET + i] = if i < n { out.q_target[i] } else if pass.is_finite() { pass } else { out.q_target[i] };
        }
        io[IO_TCP..IO_TCP + 6].copy_from_slice(&out.tcp);
        io[IO_STATUS] = f64::from(out.status);
        io[IO_LIMITED] = f64::from(out.limited);
        io[IO_SCALE] = out.scale;
        io[IO_LAG] = out.lag;
        io[IO_RESIDUAL] = out.residual;
        out.status
    })
    .unwrap_or(status::INVALID_HANDLE)
}

/// `armd_jog_commit`: `q_ref = q_cand`.
pub fn commit(handle: u32) -> u32 {
    with_slot(handle, |s| {
        s.state.commit();
        status::OK
    })
    .unwrap_or(status::INVALID_HANDLE)
}

/// `armd_jog_free`: empties the slot.
pub fn free(handle: u32) -> u32 {
    SLOT.with(|s| {
        let mut g = s.borrow_mut();
        if g.as_ref().is_some_and(|slot| slot.handle == handle) {
            *g = None;
            status::OK
        } else {
            status::INVALID_HANDLE
        }
    })
}

#[cfg(target_arch = "wasm32")]
mod exports {
    fn result_pair(s: String) -> u64 {
        let bytes = s.into_bytes().into_boxed_slice();
        let len = bytes.len();
        let ptr = Box::into_raw(bytes).cast::<u8>();
        ((ptr as u32 as u64) << 32) | len as u32 as u64
    }

    #[no_mangle]
    pub extern "C" fn armd_jog_abi() -> u32 { super::KIN_ABI }

    /// # Safety
    /// `ptr` must identify `len` readable bytes (an `armd_alloc` buffer, freed by the caller).
    /// The result is freed with `armd_free_result`.
    #[no_mangle]
    pub unsafe extern "C" fn armd_jog_init(ptr: *const u8, len: usize) -> u64 {
        if ptr.is_null() || len == 0 {
            return result_pair(super::err("INVALID_COMMAND", "empty request"));
        }
        let bytes = unsafe { std::slice::from_raw_parts(ptr, len) };
        let out = match std::str::from_utf8(bytes) {
            Ok(text) => std::panic::catch_unwind(|| super::init_json(text))
                .unwrap_or_else(|_| super::err("INTERNAL", "jog init panicked")),
            Err(e) => super::err("INVALID_COMMAND", e),
        };
        result_pair(out)
    }

    #[no_mangle]
    pub extern "C" fn armd_jog_io(handle: u32) -> u32 { super::io_ptr(handle) as u32 }

    #[no_mangle]
    pub extern "C" fn armd_jog_step(handle: u32) -> u32 { super::step(handle) }

    #[no_mangle]
    pub extern "C" fn armd_jog_commit(handle: u32) -> u32 { super::commit(handle) }

    #[no_mangle]
    pub extern "C" fn armd_jog_free(handle: u32) -> u32 { super::free(handle) }
}
