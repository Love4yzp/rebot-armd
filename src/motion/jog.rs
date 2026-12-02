//! `move_relative` `jog: true` (capability `move_relative_jog`): the action ends when its
//! straight-line path ends, without the settle phase, so a client that jogs in chunks (the
//! cockpit's SO-ARM translate stick) can send the next chunk at once. Default actions settle.

use serde_json::Value;

use super::{flag, ActiveTrajectory, MotionError, PathMode, PathTrajectory, Reference};

/// The request's `jog` flag (default false). `jog: true` is refused on `move_to`, with
/// `path: "joint"` and with a same-side approach (`precise` / `approach: "same_side"`).
pub fn parse_jog(body: &Value, relative: bool, path_mode: PathMode, same_side: bool) -> Result<bool, MotionError> {
    let jog = flag(body, "jog", false)?;
    let refused = if !jog {
        None
    } else if !relative {
        Some("jog applies to move_relative only")
    } else if path_mode == PathMode::Joint {
        Some("jog applies to path \"linear\" only")
    } else if same_side {
        Some("jog cannot be combined with precise or approach \"same_side\"")
    } else {
        None
    };
    match refused {
        Some(r) => Err(MotionError::InvalidCommand(r.into())),
        None => Ok(jog),
    }
}

/// Marks the installed path of action `id` as a jog (Legacy install; the RT install reads
/// `PlanSlot::jog`).
pub fn set_active_path_jog(active: &mut Option<ActiveTrajectory>, id: u64) {
    if let Some(Reference::Path(p)) = active.as_mut().filter(|a| a.action_id == Some(id)).map(|a| &mut a.reference) {
        p.jog = true;
    }
}

impl PathTrajectory {
    /// Ends the action at the end of the path without the settle phase.
    pub fn with_jog(mut self, jog: bool) -> Self {
        self.jog = jog;
        self
    }

    pub fn is_jog(&self) -> bool { self.jog }
}
