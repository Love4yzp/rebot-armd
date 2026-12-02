//! Workspace boundary recovery directions, outside-workspace info, and refusal message formatting.

/// Human-readable part name (`"camera"`, `"arm"`, or `"gripper"`) for a workspace geometry id.
pub fn workspace_geometry_part(gid: &str) -> &'static str {
    if gid == "camera_mount" {
        "camera"
    } else if gid.starts_with("capsule:") {
        "arm"
    } else {
        "gripper"
    }
}

/// Formats a positive workspace intrusion depth in metres (`1.0 cm` when `>= 1 mm`, else `0.1 mm`+).
pub fn write_workspace_depth(w: &mut impl core::fmt::Write, depth: f64) {
    if depth >= 0.001 {
        let cm = depth * 100.0;
        let _ = write!(w, "{cm:.1} cm");
    } else {
        let mm = (depth * 1000.0).max(0.1);
        let _ = write!(w, "{mm:.1} mm");
    }
}

/// Actionable Cartesian direction that moves an intruding point back inside the workspace.
#[derive(Debug, Clone, Copy, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum WorkspaceRecoveryDir {
    MoveBack,
    MoveForward,
    MoveRight,
    MoveLeft,
    MoveDown,
    MoveUp,
}

impl WorkspaceRecoveryDir {
    pub const fn as_en_str(self) -> &'static str {
        match self {
            Self::MoveBack => "move back",
            Self::MoveForward => "move forward",
            Self::MoveRight => "move right",
            Self::MoveLeft => "move left",
            Self::MoveDown => "move down",
            Self::MoveUp => "move up",
        }
    }

    pub(super) fn from_vec(v: [f64; 3]) -> Self {
        let [ax, ay, az] = [v[0].abs(), v[1].abs(), v[2].abs()];
        if ax >= ay && ax >= az {
            if v[0] >= 0.0 { Self::MoveForward } else { Self::MoveBack }
        } else if ay >= az {
            if v[1] >= 0.0 { Self::MoveLeft } else { Self::MoveRight }
        } else if v[2] >= 0.0 {
            Self::MoveUp
        } else {
            Self::MoveDown
        }
    }
}

/// Deepest measured-pose workspace intrusion across box faces, `max_reach`, `floor_z`, and
/// keep-out boxes (excludes self-collision). Stored inline (`Copy`, zero heap allocations).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct WorkspaceOutsideInfo {
    /// Constraint identifier (`box_{min,max}_{x,y,z}`, `max_reach`, `floor_z`, or `keepout:<name>`).
    pub edge: crate::model::HolderLabel,
    /// Human-readable part tag (`0` = gripper, `1` = camera, `2` = arm).
    pub part_kind: u8,
    /// Intrusion depth beyond the boundary in metres (`> 0`).
    pub depth_m: f64,
    /// Steepest-descent / nearest-face direction back inside the workspace.
    pub recovery_dir: WorkspaceRecoveryDir,
}

impl WorkspaceOutsideInfo {
    pub const fn part_name(self) -> &'static str {
        match self.part_kind {
            1 => "camera",
            2 => "arm",
            _ => "gripper",
        }
    }
}

/// Formats an actionable English refusal message for `GC_EXIT_OUTSIDE_WORKSPACE` naming the
/// violated edge, intrusion depth, and inward direction back inside the workspace.
pub fn write_gc_exit_outside_workspace_message(
    w: &mut impl core::fmt::Write,
    info: &WorkspaceOutsideInfo,
) {
    let cid = info.edge.as_str();
    let part = info.part_name();
    let dir = info.recovery_dir.as_en_str();
    let _ = write!(w, "{part} is ");
    write_workspace_depth(w, info.depth_m);
    if let Some((edge, recover)) = crate::workspace_msg::box_edge_info(cid) {
        let _ = write!(
            w,
            " beyond the workspace {edge} ({cid}); {recover} inside the workspace before exiting"
        );
    } else if cid == "max_reach" {
        let _ = write!(
            w,
            " beyond max reach (max_reach); {dir} inside the workspace before exiting"
        );
    } else if cid == "floor_z" {
        let _ = write!(
            w,
            " below the workspace floor (floor_z); {dir} inside the workspace before exiting"
        );
    } else if let Some(name) = cid.strip_prefix("keepout:") {
        let _ = write!(
            w,
            " inside keep-out '{name}' ({cid}); {dir} clear of keep-out '{name}' before exiting"
        );
    } else {
        let _ = write!(
            w,
            " outside workspace ({cid}); {dir} inside the workspace before exiting"
        );
    }
}
