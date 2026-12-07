//! Serializable kinematic geometry of a [`KinematicChain`]: the transforms and joint axes its
//! forward kinematics uses, without the URDF text or the inertials. The jog snapshot
//! (`src/jog/snapshot.rs`) carries it, because armd reads the URDF file once at startup and does
//! not keep its text.

use serde::{Deserialize, Serialize};

use super::KinematicChain;
use crate::kinematics::{Mat3, Vec3, IDENTITY};

/// Geometry of one movable joint: the fixed transform from the previous joint frame (or the
/// base) to the joint origin, and the unit axis in the joint frame.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct JointGeometry {
    pub name: String,
    pub pre_r: Mat3,
    pub pre_p: Vec3,
    pub axis: Vec3,
    /// armd -> model mapping: model angle = `sign * armd angle + offset_rad`.
    pub sign: f64,
    pub offset_rad: f64,
}

/// Fixed link frame attached to segment `seg` (`0` = base, `1..=dof` = joint `seg - 1`).
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct LinkFrameGeometry {
    pub name: String,
    pub seg: usize,
    pub r: Mat3,
    pub p: Vec3,
}

/// FK geometry of a chain.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct ChainGeometry {
    pub robot: String,
    pub base_link: String,
    pub tip_link: String,
    pub joints: Vec<JointGeometry>,
    /// Last joint frame -> tip_link.
    pub tip_r: Mat3,
    pub tip_p: Vec3,
    /// tip_link -> canonical end frame.
    pub tip_rot: Mat3,
    pub canonical_end_frame: bool,
    /// Named URDF link frames attached to chain segments (used to resolve `link_capsules` frames).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub link_frames: Vec<LinkFrameGeometry>,
}

impl KinematicChain {
    pub(super) fn with_static_geometry_digest(self) -> Self {
        #[cfg(not(target_arch = "wasm32"))]
        {
            let jog_geometry_digest = (self.digest_static_geometry(), self.digest_geometry_names());
            Self { jog_geometry_digest, ..self }
        }
        #[cfg(target_arch = "wasm32")]
        self
    }

    /// The FK geometry of this chain.
    pub fn geometry(&self) -> ChainGeometry {
        ChainGeometry {
            robot: self.robot.clone(),
            base_link: self.base_link.clone(),
            tip_link: self.tip_link.clone(),
            joints: (0..self.dof())
                .map(|j| JointGeometry {
                    name: self.joint_names[j].clone(),
                    pre_r: self.pre_r[j],
                    pre_p: self.pre_p[j],
                    axis: self.axis[j],
                    sign: self.sign[j],
                    offset_rad: self.offset[j],
                })
                .collect(),
            tip_r: self.tip.0,
            tip_p: self.tip.1,
            tip_rot: self.tip_rot,
            canonical_end_frame: self.canonical_end_frame,
            link_frames: self
                .link_frames
                .iter()
                .map(|(name, seg, (r, p))| LinkFrameGeometry {
                    name: name.clone(),
                    seg: *seg,
                    r: *r,
                    p: *p,
                })
                .collect(),
        }
    }

    /// A chain with `g`'s FK geometry and no inertials (gravity torques are zero). Err when the
    /// joint count, a sign, an axis or a value is invalid.
    pub fn from_geometry(g: &ChainGeometry) -> Result<Self, String> {
        let n = g.joints.len();
        if n == 0 || n > super::MAX_CHAIN_JOINTS {
            return Err(format!("a chain needs 1..={} joints, has {n}", super::MAX_CHAIN_JOINTS));
        }
        let finite = |v: &[f64]| v.iter().all(|x| x.is_finite());
        let mat_ok = |m: &Mat3| m.iter().all(|r| finite(r));
        for j in &g.joints {
            if j.sign != 1.0 && j.sign != -1.0 {
                return Err(format!("joint '{}': sign must be 1 or -1", j.name));
            }
            let an = crate::kinematics::norm(&j.axis);
            if !mat_ok(&j.pre_r) || !finite(&j.pre_p) || !finite(&[j.offset_rad]) || !an.is_finite() || (an - 1.0).abs() > 1e-9 {
                return Err(format!("joint '{}': non-finite transform or non-unit axis", j.name));
            }
        }
        if !mat_ok(&g.tip_r) || !finite(&g.tip_p) || !mat_ok(&g.tip_rot) {
            return Err("chain tip: non-finite transform".into());
        }
        let mut link_frames = Vec::with_capacity(g.link_frames.len().max(1));
        for lf in &g.link_frames {
            if lf.seg > n || !mat_ok(&lf.r) || !finite(&lf.p) {
                return Err(format!("link frame '{}': invalid segment {} or non-finite transform", lf.name, lf.seg));
            }
            link_frames.push((lf.name.clone(), lf.seg, (lf.r, lf.p)));
        }
        if link_frames.is_empty() {
            link_frames.push((g.base_link.clone(), 0, (IDENTITY, [0.0; 3])));
        }
        Ok(Self {
            #[cfg(not(target_arch = "wasm32"))]
            jog_geometry_digest: (0, 0),
            robot: g.robot.clone(),
            base_link: g.base_link.clone(),
            tip_link: g.tip_link.clone(),
            joint_names: g.joints.iter().map(|j| j.name.clone()).collect(),
            pre_r: g.joints.iter().map(|j| j.pre_r).collect(),
            pre_p: g.joints.iter().map(|j| j.pre_p).collect(),
            axis: g.joints.iter().map(|j| j.axis).collect(),
            sign: g.joints.iter().map(|j| j.sign).collect(),
            offset: g.joints.iter().map(|j| j.offset_rad).collect(),
            tip: (g.tip_r, g.tip_p),
            tip_rot: g.tip_rot,
            canonical_end_frame: g.canonical_end_frame,
            seg_mass: vec![0.0; n + 1],
            seg_com: vec![[0.0; 3]; n + 1],
            seg_inertia: vec![[[0.0; 3]; 3]; n + 1],
            urdf_limits: vec![None; n],
            link_frames,
        }.with_static_geometry_digest())
    }
}
