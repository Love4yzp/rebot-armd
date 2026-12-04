//! Native jog digests for the kinematic data exported by `geometry` and `joint_map`.

use std::hash::{DefaultHasher, Hash, Hasher};

use super::{ArmModel, KinematicChain};

impl KinematicChain {
    /// Runs at construction. These transforms are private and never change after construction.
    pub(super) fn digest_static_geometry(&self) -> u64 {
        let mut h = DefaultHasher::new();
        h.write_usize(self.dof());
        for j in 0..self.dof() {
            for row in self.pre_r[j] {
                row.map(f64::to_bits).hash(&mut h);
            }
            self.pre_p[j].map(f64::to_bits).hash(&mut h);
            self.axis[j].map(f64::to_bits).hash(&mut h);
            // Also accounts for the mapping emitted separately by the snapshot.
            h.write_u64(self.sign[j].to_bits());
            h.write_u64(self.offset[j].to_bits());
        }
        for row in self.tip.0 {
            row.map(f64::to_bits).hash(&mut h);
        }
        self.tip.1.map(f64::to_bits).hash(&mut h);
        h.write_usize(self.link_frames.len());
        for (_, seg, (r, p)) in &self.link_frames {
            h.write_usize(*seg);
            for row in r {
                row.map(f64::to_bits).hash(&mut h);
            }
            p.map(f64::to_bits).hash(&mut h);
        }
        h.finish()
    }

    fn geometry_names(&self) -> impl Iterator<Item = &str> + Clone {
        [&self.robot, &self.base_link, &self.tip_link]
            .into_iter()
            .chain(&self.joint_names)
            .map(String::as_str)
            .chain(self.link_frames.iter().map(|(n, _, _)| n.as_str()))
    }

    pub(super) fn digest_geometry_names(&self) -> u64 {
        let mut h = DefaultHasher::new();
        for name in self.geometry_names() {
            name.hash(&mut h);
        }
        h.finish()
    }
}

impl ArmModel {
    pub(crate) fn jog_kin_digest(&self, max_label_bytes: usize) -> Option<u64> {
        let mut h = DefaultHasher::new();
        match self {
            Self::RebotDevArm(offsets, correction) => {
                h.write_u8(0);
                // The built-in joint map has sign +1 and these same offsets.
                offsets.map(f64::to_bits).hash(&mut h);
                correction.is_some().hash(&mut h);
                if let Some(c) = correction {
                    for j in &c.joints {
                        let crate::kinematics::JointCorrection {
                            offset_rad,
                            scale,
                            tilt_rad,
                            origin_m,
                        } = j;
                        h.write_u64(offset_rad.to_bits());
                        h.write_u64(scale.to_bits());
                        tilt_rad.map(f64::to_bits).hash(&mut h);
                        origin_m.map(f64::to_bits).hash(&mut h);
                    }
                }
            }
            Self::Chain(c) => {
                h.write_u8(1);
                if c.joint_names.len() != c.dof() {
                    return None;
                }
                let (geometry, names) = c.jog_geometry_digest;
                h.write_u64(geometry);
                // Startup labels can be large. A control owner does not mutate them.
                h.write_u64(
                    if c.geometry_names().all(|name| name.len() <= max_label_bytes) {
                        c.digest_geometry_names()
                    } else {
                        names
                    },
                );
                for row in c.tip_rot {
                    row.map(f64::to_bits).hash(&mut h);
                }
                c.canonical_end_frame.hash(&mut h);
            }
        }
        Some(h.finish())
    }
}
