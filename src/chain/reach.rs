use super::{k, ArmModel, FrameRef, Vec3, MAX_CHAIN_JOINTS};

fn reach_coefficient(distance: f64, links: Option<&[k::Link; 6]>, joint: usize) -> f64 {
    if let Some(links) = links {
        let link = &links[joint];
        // FK applies this angular gain per radian of commanded joint travel.
        return distance * (link.s * link.gain).abs().max(1.0);
    }
    distance
}

impl ArmModel {
    /// For each arm joint, an upper bound on tip-attached point motion per commanded radian.
    /// The link lengths plus `max_offset` bound the radius around the joint axis.
    pub fn joint_reach(&self, max_offset: f64) -> [f64; MAX_CHAIN_JOINTS] {
        let n = self.arm_dof();
        // on the stack: the control tick builds workspace evaluators (no allocation)
        let mut origins = [[0.0; 3]; MAX_CHAIN_JOINTS];
        let (end, links) = match self {
            Self::RebotDevArm(off, c) => {
                let f = k::frames_prepared(off, c.as_deref());
                origins[..f.origins.len()].copy_from_slice(&f.origins);
                (f.end.p, c.as_deref().map(|c| k::links_of(Some(c))))
            }
            Self::Chain(c) => {
                let f = c.frames(&[0.0; MAX_CHAIN_JOINTS]);
                origins[..n].copy_from_slice(&f.origins[..n]);
                (f.end.p, None)
            }
        };
        let mut reach = [0.0; MAX_CHAIN_JOINTS];
        let mut acc = max_offset + k::norm(&k::sub(&end, &origins[n - 1]));
        for j in (0..n).rev() {
            reach[j] = reach_coefficient(acc, links, j);
            if j > 0 {
                acc += k::norm(&k::sub(&origins[j], &origins[j - 1]));
            }
        }
        reach
    }

    /// Upper bound on Cartesian motion per joint for a point at local distance `max_offset`
    /// inside `frame`.
    pub fn joint_reach_for_frame(
        &self,
        frame: FrameRef,
        max_offset: f64,
    ) -> [f64; MAX_CHAIN_JOINTS] {
        let n = self.arm_dof();
        match frame {
            FrameRef::BaseRel(_, _) => [0.0; MAX_CHAIN_JOINTS],
            FrameRef::End => self.joint_reach(max_offset),
            FrameRef::SegRel(s, _, rel_p) => {
                let s = s.min(n.saturating_sub(1));
                let (origins, links): ([Vec3; MAX_CHAIN_JOINTS], _) = match self {
                    Self::RebotDevArm(off, c) => {
                        let f = k::frames_prepared(off, c.as_deref());
                        let mut arr = [[0.0; 3]; MAX_CHAIN_JOINTS];
                        arr[..6].copy_from_slice(&f.origins);
                        (arr, c.as_deref().map(|c| k::links_of(Some(c))))
                    }
                    Self::Chain(c) => (c.frames(&[0.0; MAX_CHAIN_JOINTS]).origins, None),
                };
                let mut reach = [0.0; MAX_CHAIN_JOINTS];
                let mut acc = max_offset + k::norm(&rel_p);
                for j in (0..=s).rev() {
                    reach[j] = reach_coefficient(acc, links, j);
                    if j > 0 {
                        acc += k::norm(&k::sub(&origins[j], &origins[j - 1]));
                    }
                }
                reach
            }
        }
    }
}

#[cfg(test)]
#[path = "../../tests/model/reach_gain.rs"]
mod tests;
