//! Canonical input digest for the native WASM jog token. Only committed owner state and
//! the immutable off-thread publication use this function.

use std::hash::{DefaultHasher, Hash, Hasher};

use crate::keepout::Keepout;
use crate::model::{
    ArmConfig, KeepoutBox, WorkspacePolicy, MAX_KEEPOUT_BOXES, MAX_LINK_CAPSULES,
    MAX_SELF_COLLISION_PAIRS,
};

use super::snapshot::{
    JogCaps, DEFAULT_SIGMA0, JOG_MAX_DOF, JOINT_MAP_CONVENTION, KIN_ABI, SNAPSHOT_SCHEMA,
};

/// Tool point layers are checked individually here because profile validation bounds
/// their effective union after deduplication. Oversized startup-only inputs are digested
/// before ownership is established, so the RT work does not depend on their size.
const MAX_POINTS_PER_LAYER: usize = crate::tool::MAX_EFFECTIVE_CHECK_POINTS;
const MAX_LABEL_BYTES: usize = 256;

/// The ordered boxes emitted in the snapshot. Both snapshot building and hashing use
/// the same fallback when no runtime keep-out list has been installed.
pub(crate) fn keepout_lists<'a>(
    cfg: &'a ArmConfig,
    keepout: &'a Keepout,
) -> (&'a [KeepoutBox], &'a [KeepoutBox]) {
    let profile = keepout.profile.as_deref().unwrap_or_else(|| {
        cfg.workspace
            .as_ref()
            .map_or(&[], |ws| ws.keepout_boxes.as_slice())
    });
    (profile, &keepout.runtime_boxes)
}

/// Digest of the exact kinematic inputs, including the daemon's boot identity. This is
/// a local content identifier. Zero means an input exceeds the bounded jog domain.
/// The live served period is hashed alongside the kinematic configuration.
pub fn kin_content_hash(
    cfg: &ArmConfig,
    keepout: &Keepout,
    joint_zero_offsets: &[f32],
    served_period_bits: u64,
    boot: u64,
) -> u64 {
    let (profile_boxes, runtime_boxes) = keepout_lists(cfg, keepout);
    if cfg.dof > JOG_MAX_DOF
        || cfg.joint_names.len() > JOG_MAX_DOF
        || cfg.limits.len() > JOG_MAX_DOF
        || joint_zero_offsets.len() > JOG_MAX_DOF
        || profile_boxes.len().saturating_add(runtime_boxes.len()) > MAX_KEEPOUT_BOXES
        || !profile_boxes.iter().chain(runtime_boxes).all(box_fits)
        || cfg.workspace.as_ref().is_some_and(|ws| !workspace_fits(ws))
    {
        return 0;
    }
    let Some(bulk_digest) = (if bulk_fits(cfg) {
        Some(digest_bulk(cfg))
    } else {
        cfg.jog_bulk_digest
    }) else {
        return 0;
    };
    let Some(arm_digest) = cfg.arm_model.jog_kin_digest(MAX_LABEL_BYTES) else {
        return 0;
    };

    let mut h = DefaultHasher::new();
    h.write_u64(boot);
    h.write_u32(SNAPSHOT_SCHEMA);
    h.write_u32(KIN_ABI);
    JOINT_MAP_CONVENTION.hash(&mut h);
    crate::wasm_api::jog::BUILD_ID.hash(&mut h);
    h.write_u64(arm_digest);
    cfg.dof.hash(&mut h);
    cfg.arm_dof().hash(&mut h);
    cfg.gripper_index().hash(&mut h);
    cfg.arm_joints().hash(&mut h);
    h.write_u64(bulk_digest);
    cfg.tcp_offset.map(f64::to_bits).hash(&mut h);
    for row in cfg
        .arm_model
        .r_end_cam(&cfg.camera_mount, f64::from(cfg.camera_mount.tilt_deg))
    {
        row.map(f64::to_bits).hash(&mut h);
    }
    cfg.workspace.is_some().hash(&mut h);
    if let Some(ws) = &cfg.workspace {
        hash_workspace(&mut h, ws);
    }
    (profile_boxes.len() + runtime_boxes.len()).hash(&mut h);
    for b in profile_boxes.iter().chain(runtime_boxes) {
        hash_box(&mut h, b);
    }
    cfg.limits.len().hash(&mut h);
    for (index, limit) in cfg.limits.iter().enumerate() {
        h.write_u32(limit.min_position.to_bits());
        h.write_u32(limit.max_position.to_bits());
        h.write_u32(limit.max_velocity.to_bits());
        h.write_u32(cfg.servo_velocity_cap(index, limit.max_velocity).to_bits());
    }
    h.write_u32(cfg.servo_max_lead_rad.to_bits());
    h.write_u64(served_period_bits);
    joint_zero_offsets.len().hash(&mut h);
    for z in joint_zero_offsets {
        h.write_u32(z.to_bits());
    }
    let caps = JogCaps::from_config(cfg);
    h.write_u64(caps.linear_mps.to_bits());
    h.write_u64(caps.angular_rps.to_bits());
    h.write_u64(caps.view_wmax_rps.to_bits());
    h.write_u64(caps.look_wmax_base_rps.to_bits());
    h.write_u64(crate::kinematics::PAR.w.to_bits());
    h.write_u64(DEFAULT_SIGMA0.to_bits());
    let lag = super::lag::resolve_inline(cfg, f64::from_bits(served_period_bits));
    h.write_u64(lag.feedback_age_s.to_bits());
    h.write_u64(lag.period_s.to_bits());
    for j in 0..lag.arm_dof {
        h.write_u64(lag.tau_s[j].to_bits());
        h.write_u64(lag.dead_band_rad[j].to_bits());
        match lag.caps[j] {
            super::lag::ResolvedJointCap::Uncapped => h.write_u8(0),
            super::lag::ResolvedJointCap::Capped(v) => {
                h.write_u8(1);
                h.write_u64(v.to_bits());
            }
            super::lag::ResolvedJointCap::Error(e) => {
                h.write_u8(2);
                h.write_u8(e.tag());
            }
        }
    }
    match super::snapshot::resolve_jog_floor_margin_inline(cfg) {
        Ok(margin) => {
            h.write_u8(1);
            h.write_u64(margin.to_bits());
        }
        Err(()) => h.write_u8(0),
    }
    let super::snapshot::JogLimitMode::Stop = super::snapshot::resolve_jog_limit_mode(cfg);
    h.write_u8(0);
    h.finish().max(1)
}

fn label_fits(label: &str) -> bool {
    label.len() <= MAX_LABEL_BYTES
}

fn box_fits(b: &KeepoutBox) -> bool {
    label_fits(&b.name)
}

fn workspace_fits(ws: &WorkspacePolicy) -> bool {
    ws.check_points_end_m.len() <= MAX_POINTS_PER_LAYER
        && ws.keepout_boxes.len() <= MAX_KEEPOUT_BOXES
        && ws.link_capsules.len() <= MAX_LINK_CAPSULES
        && ws.self_collision_pairs.len() <= MAX_SELF_COLLISION_PAIRS
        && ws.keepout_boxes.iter().all(box_fits)
}

fn bulk_fits(cfg: &ArmConfig) -> bool {
    cfg.permanent_tool_check_points_end_m.len() <= MAX_POINTS_PER_LAYER
        && cfg.transient_payload_check_points_end_m.len() <= MAX_POINTS_PER_LAYER
        && cfg.joint_names.iter().all(|n| label_fits(n))
        && cfg.workspace.as_ref().is_none_or(|ws| {
            ws.link_capsules
                .iter()
                .all(|c| label_fits(&c.id) && label_fits(&c.frame))
                && ws
                    .self_collision_pairs
                    .iter()
                    .flatten()
                    .all(|n| label_fits(n))
        })
}

/// Precompute oversized inputs in the final startup profile, after resolving the tool overlay.
/// The native owner only updates the workspace floor and boxes at runtime. The point layers,
/// joint names and capsule metadata below are immutable for the lifetime of that owner.
#[doc(hidden)]
pub fn prepare_jog_bulk_digest(cfg: &mut ArmConfig) {
    cfg.jog_bulk_digest = (!bulk_fits(cfg)).then(|| digest_bulk(cfg));
}

fn digest_bulk(cfg: &ArmConfig) -> u64 {
    let mut h = DefaultHasher::new();
    cfg.joint_names.hash(&mut h);
    hash_points(&mut h, &cfg.permanent_tool_check_points_end_m);
    hash_points(&mut h, &cfg.transient_payload_check_points_end_m);
    if let Some(ws) = &cfg.workspace {
        ws.link_capsules.len().hash(&mut h);
        for c in &ws.link_capsules {
            c.id.hash(&mut h);
            c.frame.hash(&mut h);
        }
        ws.self_collision_pairs.hash(&mut h);
    }
    h.finish()
}

fn hash_points(h: &mut DefaultHasher, points: &[[f32; 3]]) {
    points.len().hash(h);
    for point in points {
        point.map(f32::to_bits).hash(h);
    }
}

fn hash_box(h: &mut DefaultHasher, b: &KeepoutBox) {
    let KeepoutBox { name, min_m, max_m } = b;
    name.hash(h);
    min_m.map(f32::to_bits).hash(h);
    max_m.map(f32::to_bits).hash(h);
}

fn hash_workspace(h: &mut DefaultHasher, ws: &WorkspacePolicy) {
    let WorkspacePolicy {
        floor_z_m,
        box_min_m,
        box_max_m,
        max_reach_m,
        check_points_end_m,
        keepout_boxes,
        link_capsules,
        self_collision_enabled,
        self_collision_min_clearance_m,
        self_collision_pairs: _,
    } = ws;
    h.write_u32(floor_z_m.to_bits());
    box_min_m.map(f32::to_bits).hash(h);
    box_max_m.map(f32::to_bits).hash(h);
    max_reach_m.map(f32::to_bits).hash(h);
    hash_points(h, check_points_end_m);
    keepout_boxes.len().hash(h);
    for b in keepout_boxes {
        hash_box(h, b);
    }
    link_capsules.len().hash(h);
    for c in link_capsules {
        let crate::model::LinkCapsule {
            id: _,
            frame: _,
            a_m,
            b_m,
            radius_m,
        } = c;
        a_m.map(f32::to_bits).hash(h);
        b_m.map(f32::to_bits).hash(h);
        h.write_u32(radius_m.to_bits());
    }
    self_collision_enabled.hash(h);
    // Zero, of either sign, is omitted from the snapshot by serde.
    h.write_u32(if *self_collision_min_clearance_m == 0.0 {
        0
    } else {
        self_collision_min_clearance_m.to_bits()
    });
}

#[cfg(test)]
#[path = "content_hash_tests.rs"]
mod tests;
