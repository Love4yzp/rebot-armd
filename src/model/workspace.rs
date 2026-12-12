use serde::{Deserialize, Serialize};

/// Gravity model: the built-in B601-DM model or the inertials of the profile URDF
/// (`urdf` + `chain`, src/chain.rs).
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq, Eq)]
pub enum GravityModel { RebotDevArm, Urdf }

/// Kinematic model used for the Cartesian workspace check and Cartesian actions: the
/// built-in B601-DM model or the profile URDF chain (`urdf` + `chain`, src/chain.rs).
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq, Eq)]
pub enum KinematicsModel { RebotDevArm, Urdf }

fn is_zero_f32(v: &f32) -> bool { *v == 0.0 }

/// Server-side Cartesian safety box, checked on the end_link pose (src/kinematics.rs).
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct WorkspacePolicy {
    /// No check point may go below this height (m, base frame).
    pub floor_z_m: f32,
    pub box_min_m: [f32; 3],
    pub box_max_m: [f32; 3],
    /// Maximum distance from the shoulder (J2) axis to the end_link origin (m).
    #[serde(default)]
    pub max_reach_m: Option<f32>,
    /// Points in end_link coordinates (m) that must stay inside the box and above the floor.
    pub check_points_end_m: Vec<[f32; 3]>,
    /// Boxes (base frame) no check point may enter. A runtime list
    /// (`/api/v1/workspace/keepout`) replaces this one.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub keepout_boxes: Vec<KeepoutBox>,
    /// Optional collision capsules attached to arm links / kinematic frames.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub link_capsules: Vec<LinkCapsule>,
    /// Enable link-link self-collision checking across `self_collision_pairs`.
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub self_collision_enabled: bool,
    /// Minimum required clearance (m) between self-collision capsule pairs (default 0.0).
    #[serde(default, skip_serializing_if = "is_zero_f32")]
    pub self_collision_min_clearance_m: f32,
    /// Non-adjacent `link_capsules` id pairs checked for self-collision.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub self_collision_pairs: Vec<[String; 2]>,
}

/// Most keep-out boxes a profile or the runtime list may hold.
pub const MAX_KEEPOUT_BOXES: usize = 16;

/// Most link capsules a workspace policy may define.
pub const MAX_LINK_CAPSULES: usize = 16;

/// Most self-collision capsule pairs a workspace policy may define.
pub const MAX_SELF_COLLISION_PAIRS: usize = 64;

/// Capsule attached to a link/kinematic frame for workspace and keep-out checks.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct LinkCapsule {
    pub id: String,
    pub frame: String,
    pub a_m: [f32; 3],
    pub b_m: [f32; 3],
    pub radius_m: f32,
}

/// Axis-aligned keep-out box in the base frame (m).
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct KeepoutBox {
    pub name: String,
    pub min_m: [f32; 3],
    pub max_m: [f32; 3],
}

impl KeepoutBox {
    /// Validate a box list: at most [`MAX_KEEPOUT_BOXES`], names 1..=64 bytes, finite, min < max per axis.
    pub fn validate_list(boxes: &[KeepoutBox]) -> Result<(), String> {
        if boxes.len() > MAX_KEEPOUT_BOXES {
            return Err(format!("at most {MAX_KEEPOUT_BOXES} keep-out boxes"));
        }
        for b in boxes {
            if b.name.is_empty() || b.name.len() > 64 {
                return Err("keep-out box name must be 1..64 bytes".into());
            }
            if !b.min_m.iter().chain(&b.max_m).all(|v| v.is_finite())
                || b.min_m.iter().zip(&b.max_m).any(|(lo, hi)| lo >= hi) {
                return Err(format!("keep-out box '{}': finite values and min_m < max_m on every axis", b.name));
            }
        }
        Ok(())
    }
}

impl WorkspacePolicy {
    pub fn rebot_dm() -> Self {
        // Corners of the URDF gripper envelope in end_link: X[-0.160, 0], Y[+-0.0925], Z[+-0.0347].
        let mut corners = Vec::with_capacity(8);
        for x in [-0.160f32, 0.0] {
            for y in [-0.0925f32, 0.0925] {
                for z in [-0.0347f32, 0.0347] { corners.push([x, y, z]); }
            }
        }
        Self {
            floor_z_m: 0.0,
            box_min_m: [-0.60, -0.60, -1.0],
            box_max_m: [0.60, 0.60, 0.80],
            max_reach_m: Some(0.52),
            check_points_end_m: corners,
            keepout_boxes: Vec::new(),
            // Link capsules enclosing sim/mujoco/models/rebot_b601dm_scene.xml collision boxes + ~4-5 mm margin,
            // plus base_link pedestal + base_plate and link6 wrist housing for non-adjacent self-collision checks:
            // - base_link: pedestal z>=0.014 of the URDF base_link mesh (max_d 53.2 mm <= r=0.055; z 0.040..0.070 keeps
            //   the dome 0.125 m high: the real pedestal ends at z 0.0877, a segment top at 0.080 put the dome 46 mm above it)
            // - base_plate: mounting flange [-0.07,0.07]x[-0.10,0.10]x[0,0.014] (max_d 83.2 mm <= r=0.084)
            // - link2: box pos [-0.132, 0, -0.0316], size [0.1605, 0.0285, 0.0337] (half-diag 44.1 mm) -> r=0.050
            // - link3: box pos [0.1222, -0.03, -0.0311], size [0.1489, 0.0525, 0.0401] (half-diag 66.1 mm) -> r=0.071
            // - link4: box pos [0.0449, -0.03, -0.03], size [0.0729, 0.058, 0.0334] (half-diag 66.9 mm) -> r=0.072
            // - link5: fitted to the URDF link5 mesh (max_d 44.3 mm <= r=0.050, 5.7 mm margin); the MuJoCo box (half-diag
            //   52.0 mm) overstates the part. With r=0.057 / base top 0.080 the folded rest pose (HOME, J 0) sat on the
            //   base_link-link5 bound under the live kinematic correction (T21); now >= 17 mm at rest, >= 5 mm within +-2 deg.
            // - link6: box pos [0, 0, 0.0242], size [0.0385, 0.0318, 0.029] (max corner dist 51.6 mm) -> r=0.052
            link_capsules: vec![
                LinkCapsule {
                    id: "base_link".into(),
                    frame: "base_link".into(),
                    a_m: [0.0, 0.0, 0.040],
                    b_m: [0.0, 0.0, 0.070],
                    radius_m: 0.055,
                },
                LinkCapsule {
                    id: "base_plate".into(),
                    frame: "base_link".into(),
                    a_m: [0.0, -0.05, 0.007],
                    b_m: [0.0, 0.05, 0.007],
                    radius_m: 0.084,
                },
                LinkCapsule {
                    id: "link2".into(),
                    frame: "link2".into(),
                    a_m: [0.020, 0.0, -0.0316],
                    b_m: [-0.284, 0.0, -0.0316],
                    radius_m: 0.050,
                },
                LinkCapsule {
                    id: "link3".into(),
                    frame: "link3".into(),
                    a_m: [-0.015, -0.030, -0.0311],
                    b_m: [0.260, -0.030, -0.0311],
                    radius_m: 0.071,
                },
                LinkCapsule {
                    id: "link4".into(),
                    frame: "link4".into(),
                    a_m: [-0.015, -0.030, -0.030],
                    b_m: [0.105, -0.030, -0.030],
                    radius_m: 0.072,
                },
                LinkCapsule {
                    id: "link5".into(),
                    frame: "link5".into(),
                    a_m: [-0.0028, 0.0, 0.010],
                    b_m: [-0.0028, 0.0, 0.060],
                    radius_m: 0.050,
                },
                LinkCapsule {
                    id: "link6".into(),
                    frame: "link6".into(),
                    a_m: [0.0, 0.0, 0.008],
                    b_m: [0.0, 0.0, 0.04],
                    radius_m: 0.052,
                },
            ],
            self_collision_enabled: true,
            self_collision_min_clearance_m: 0.0,
            self_collision_pairs: vec![
                ["base_link".into(), "link4".into()],
                ["base_link".into(), "link5".into()],
                ["base_link".into(), "link6".into()],
                ["base_plate".into(), "link4".into()],
                ["base_plate".into(), "link5".into()],
                ["base_plate".into(), "link6".into()],
            ],
        }
    }

    /// Whether self-collision checking is actively configured with non-empty valid pairs.
    pub fn self_collision_covered(&self) -> bool {
        self.self_collision_enabled
            && !self.self_collision_pairs.is_empty()
            && self.self_collision_pairs.iter().all(|[a, b]| {
                a != b
                    && self.link_capsules.iter().any(|c| c.id == *a)
                    && self.link_capsules.iter().any(|c| c.id == *b)
            })
    }

    /// Copy with `floor_z`, outer `box`, and `max_reach` disabled (used by `park` so it
    /// can escape outer workspace violations while still enforcing `keepout_boxes`).
    pub fn keepout_only(&self) -> Self {
        Self {
            floor_z_m: f32::NEG_INFINITY,
            box_min_m: [f32::NEG_INFINITY; 3],
            box_max_m: [f32::INFINITY; 3],
            max_reach_m: None,
            check_points_end_m: self.check_points_end_m.clone(),
            keepout_boxes: self.keepout_boxes.clone(),
            link_capsules: self.link_capsules.clone(),
            self_collision_enabled: self.self_collision_enabled,
            self_collision_min_clearance_m: self.self_collision_min_clearance_m,
            self_collision_pairs: self.self_collision_pairs.clone(),
        }
    }

    pub fn validate(&self) -> Result<(), String> {
        let finite3 = |v: &[f32; 3]| v.iter().all(|x| x.is_finite());
        let valid_cp = |v: &[f32; 3]| {
            finite3(v)
                && (f64::from(v[0]).powi(2) + f64::from(v[1]).powi(2) + f64::from(v[2]).powi(2))
                    .sqrt()
                    <= crate::tool::MAX_CHECK_POINT_NORM_M
        };
        if !self.floor_z_m.is_finite() || !finite3(&self.box_min_m) || !finite3(&self.box_max_m)
            || self.box_min_m.iter().zip(&self.box_max_m).any(|(lo, hi)| lo >= hi)
            || self.max_reach_m.is_some_and(|r| !r.is_finite() || r <= 0.0)
            || self.check_points_end_m.is_empty() || self.check_points_end_m.len() > 32
            || !self.check_points_end_m.iter().all(valid_cp) {
            return Err("Invalid workspace policy: finite values, box_min < box_max, 1..32 check points within 0.50 m".into());
        }
        if self.link_capsules.len() > MAX_LINK_CAPSULES {
            return Err(format!("Invalid workspace policy: at most {MAX_LINK_CAPSULES} link_capsules"));
        }
        let mut ids = std::collections::HashSet::with_capacity(self.link_capsules.len());
        for (i, c) in self.link_capsules.iter().enumerate() {
            if c.id.is_empty() || c.id.len() > 64 {
                return Err(format!("Invalid workspace policy: link_capsules[{i}] id must be 1..64 bytes"));
            }
            if !ids.insert(c.id.as_str()) {
                return Err(format!("Invalid workspace policy: duplicate link_capsule id '{}'", c.id));
            }
            if c.frame.is_empty() {
                return Err(format!("Invalid workspace policy: link_capsules[{i}] ('{}') frame must not be empty", c.id));
            }
            if !finite3(&c.a_m) || !finite3(&c.b_m) || !c.radius_m.is_finite() || c.radius_m < 0.0 {
                return Err(format!("Invalid workspace policy: link_capsules[{i}] ('{}') requires finite endpoints and radius_m >= 0", c.id));
            }
        }
        if !self.self_collision_min_clearance_m.is_finite() || self.self_collision_min_clearance_m < 0.0 {
            return Err("Invalid workspace policy: self_collision_min_clearance_m must be finite and >= 0".into());
        }
        if self.self_collision_pairs.len() > MAX_SELF_COLLISION_PAIRS {
            return Err(format!("Invalid workspace policy: at most {MAX_SELF_COLLISION_PAIRS} self_collision_pairs"));
        }
        let mut pair_set = std::collections::HashSet::with_capacity(self.self_collision_pairs.len());
        for (i, [a, b]) in self.self_collision_pairs.iter().enumerate() {
            if !ids.contains(a.as_str()) {
                return Err(format!("Invalid workspace policy: self_collision_pairs[{i}] references unknown link_capsule id '{a}'"));
            }
            if !ids.contains(b.as_str()) {
                return Err(format!("Invalid workspace policy: self_collision_pairs[{i}] references unknown link_capsule id '{b}'"));
            }
            if a == b {
                return Err(format!("Invalid workspace policy: self_collision_pairs[{i}] cannot pair '{a}' with itself"));
            }
            let key = if a.as_str() <= b.as_str() { (a.as_str(), b.as_str()) } else { (b.as_str(), a.as_str()) };
            if !pair_set.insert(key) {
                return Err(format!("Invalid workspace policy: duplicate self_collision_pairs[{i}] ('{a}', '{b}')"));
            }
        }
        KeepoutBox::validate_list(&self.keepout_boxes)
    }
}

/// Camera mount relative to end_link (see `kinematics::cam_mount`). Defaults match the
/// cockpit defaults (`CFG.view.camFlip = false`, `camRotDeg = 0`); `tilt_deg` 0 means the
/// optical axis is end_link x.
#[derive(Debug, Clone, Default, Serialize, Deserialize, PartialEq)]
#[serde(default)]
pub struct CameraMount {
    pub flip: bool,
    pub rot_deg: f32,
    pub tilt_deg: f32,
    /// Camera position in end_link (m). When set it is added to the workspace check points.
    /// No default: the real position needs measuring.
    pub offset_m: Option<[f32; 3]>,
    /// Camera body (housing and holder) as a box [width along x_cam, height along y_cam,
    /// depth behind the lens along −z_cam] (m), lens at the centre of its front face. Kept
    /// above the table on every grasp sub-motion; None = [`CAMERA_BODY_DEFAULT_M`].
    #[serde(skip_serializing_if = "Option::is_none")]
    pub body_size_m: Option<[f32; 3]>,
    /// Calibrated R_end_cam as a unit quaternion [w, x, y, z] (camera calibration wizard).
    /// When set it replaces `flip` / `rot_deg` / `tilt_deg` for every consumer;
    /// `tilt_deg` is then kept as the derived tilt ([`crate::kinematics::derived_tilt_deg`]).
    /// Must be unit within [`Q_UNIT_TOL`]; it is normalised when loaded.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub q_end_cam: Option<[f64; 4]>,
}

/// Tolerance on |q| - 1 of `camera_mount.q_end_cam`.
pub const Q_UNIT_TOL: f64 = 1e-3;

/// `q` normalised, or why it is not a unit quaternion within [`Q_UNIT_TOL`].
pub fn unit_quaternion(q: &[f64; 4]) -> Result<[f64; 4], String> {
    let n = q.iter().map(|v| v * v).sum::<f64>().sqrt();
    if !q.iter().all(|v| v.is_finite()) || (n - 1.0).abs() > Q_UNIT_TOL {
        return Err(format!("camera_mount.q_end_cam must be a unit quaternion [w, x, y, z] (|q| = 1 within {Q_UNIT_TOL})"));
    }
    Ok(q.map(|v| v / n))
}

/// reCamera housing 40 x 40 x 36.5 mm in the v8 holder (reBot-DevArm
/// hardware/camera-mounts/recamera-mounts/v8/generate_recamera_mount.py: 0.3 mm clearance,
/// 3 mm walls, 7 mm ears each side, 3 mm support below and top bar above, 3.5 mm rear lip):
/// 54.6 x 46.6 x 40 mm, rounded up.
pub const CAMERA_BODY_DEFAULT_M: [f32; 3] = [0.055, 0.047, 0.040];

impl CameraMount {
    /// Shared by profile admission and calibration archive validation.
    pub(crate) fn validate_body_size(&self) -> Result<(), String> {
        if self.body_size_m.is_some_and(|b| !b.iter().all(|v| v.is_finite() && *v > 0.0 && *v <= 0.2)) {
            return Err("camera_mount.body_size_m must be three sizes in (0, 0.2] m".into());
        }
        Ok(())
    }

    /// The body box size in use.
    pub fn body_size(&self) -> [f32; 3] { self.body_size_m.unwrap_or(CAMERA_BODY_DEFAULT_M) }

    /// Check `q_end_cam` and normalise it in place.
    pub fn normalise_q(&mut self) -> Result<(), String> {
        if let Some(q) = &self.q_end_cam { self.q_end_cam = Some(unit_quaternion(q)?); }
        Ok(())
    }
}
