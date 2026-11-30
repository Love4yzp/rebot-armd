//! Directional upper bound for signed depth on an affine joint step.
use super::{k, workspace_certificate::linear_exec_err_f32, ArmModel, FrameRef, Mat3, WorkspaceEvaluator, MAX_CHAIN_JOINTS};
use std::cell::OnceCell;

// Bound the f64 FK/reach error in metres relative to the sum of absolute
// translation magnitudes. This covers the admitted matrix/axis defects,
// rounded angle maps (each input <= 64 rad), libm sin/cos and roundoff in
// at most eight joint transforms, the tip and the tool point transform.
const FK_REL_PAD: f64 = 1e-9;
const ROT_TOL: f64 = 1e-12;
const MAX_ANGLE: f64 = 64.0;

pub(super) struct LinearStep<'a> {
    a: &'a [f32],
    b: &'a [f32],
    dof: usize,
    prepared: OnceCell<Option<PreparedStep>>,
}

struct PreparedStep {
    // Weights for the reach that already includes the gain of the distal joint.
    curvature_weights: [f64; MAX_CHAIN_JOINTS],
    exec_error: [f64; MAX_CHAIN_JOINTS],
    model_pad: f64,
}

pub(super) struct HalfspaceBound {
    curvature: f64,
    pad: f64,
}

impl<'a> LinearStep<'a> {
    pub(super) fn new(a: &'a [f32], b: &'a [f32], dof: usize) -> Self {
        Self { a, b, dof, prepared: OnceCell::new() }
    }

    pub(super) fn geometry_bound(
        &self, eval: &WorkspaceEvaluator<'_>, geom: usize, width: f64,
    ) -> Option<HalfspaceBound> {
        let step = self.prepared.get_or_init(|| self.prepare(eval.model)).as_ref()?;
        let (reach, local_scale) = if geom < eval.num_end_pts {
            (&eval.end_reach, 0.0)
        } else {
            let i = geom - eval.num_end_pts;
            let (frame, a, b, radius) = eval.capsules[i];
            let rel = match frame? {
                FrameRef::SegRel(_, r, p) if rigid_rotation(&r) => k::norm(&p),
                FrameRef::End => 0.0,
                _ => return None,
            };
            (&eval.cap_reaches[i], rel + k::norm(&a).max(k::norm(&b)) + radius.abs())
        };
        // The absolute model scale covers cancellation when reach computes
        // link lengths by differencing joint origins in world coordinates.
        let fk_pad = (step.model_pad + FK_REL_PAD * (reach[0] + local_scale)).next_up();
        let mut m2: f64 = 0.0;
        let mut exec: f64 = 0.0;
        for (j, r) in reach.iter().copied().enumerate().take(self.dof) {
            // The reach entry contains one (distal) gain. Double the additive
            // allowance to cover scaling of the residual for gains up to two.
            let r = (r + 2.0 * fk_pad).next_up();
            m2 = (m2 + (step.curvature_weights[j] * r).next_up()).next_up();
            exec = (exec + (step.exec_error[j] * r).next_up()).next_up();
        }
        let curvature = ((m2 * width).next_up() * width).next_up();
        // One allowance for rounded chord endpoints, one for the executed
        // interior. Clearance arithmetic adds a slot-specific term in peak().
        let pad = (2.0 * (exec + fk_pad).next_up()).next_up();
        (curvature.is_finite() && pad.is_finite()).then_some(HalfspaceBound { curvature, pad })
    }

    fn prepare(&self, model: &ArmModel) -> Option<PreparedStep> {
        if self.dof != model.arm_dof() { return None; }
        let mut gains = [1.0; MAX_CHAIN_JOINTS];
        let mut scale = 1.0;
        match model {
            ArmModel::RebotDevArm(offsets, correction) => {
                scale += k::norm(&k::END_TRANS);
                for (j, link) in k::links_of(correction.as_deref()).iter().enumerate() {
                    gains[j] = (link.s * link.gain).abs().max(1.0);
                    let qmax = f64::from(self.a[j].abs().max(self.b[j].abs()));
                    if !(qmax <= MAX_ANGLE && offsets[j].abs() <= MAX_ANGLE
                        && link.offset.abs() <= MAX_ANGLE && gains[j] <= 2.0)
                    {
                        return None;
                    }
                    if !rigid_rotation(&link.r) { return None; }
                    scale += k::norm(&link.p);
                }
            }
            ArmModel::Chain(chain) => {
                if !rigid_rotation(&chain.tip_rot) || !rigid_rotation(&chain.tip.0) {
                    return None;
                }
                scale += k::norm(&chain.tip.1);
                for j in 0..self.dof {
                    let qmax = self.a[j].abs().max(self.b[j].abs());
                    if !(f64::from(qmax) <= MAX_ANGLE && chain.offset[j].abs() <= MAX_ANGLE
                        && (k::norm(&chain.axis[j]) - 1.0).abs() <= ROT_TOL
                        && rigid_rotation(&chain.pre_r[j]))
                    {
                        return None;
                    }
                    scale += k::norm(&chain.pre_p[j]);
                }
            }
        }
        if !scale.is_finite() { return None; }
        let mut curvature_weights = [0.0; MAX_CHAIN_JOINTS];
        let mut exec_error = [0.0; MAX_CHAIN_JOINTS];
        let mut proximal_travel: f64 = 0.0;
        for j in 0..self.dof {
            let (a, b) = (f64::from(self.a[j]), f64::from(self.b[j]));
            if a == b { continue; }
            let delta = (b - a).abs().next_up();
            // qmax for the final addition must cover errors before it (the
            // exact interpolant lies between a and b).
            let err = linear_exec_err_f32(delta, 0.0);
            exec_error[j] = linear_exec_err_f32(delta, (a.abs().max(b.abs()) + err).next_up());
            let angular = (gains[j] * delta).next_up();
            curvature_weights[j] = (delta * (2.0 * proximal_travel + angular).next_up()).next_up();
            proximal_travel = (proximal_travel + angular).next_up();
        }
        Some(PreparedStep { curvature_weights, exec_error, model_pad: (FK_REL_PAD * scale).next_up() })
    }
}

fn rigid_rotation(r: &Mat3) -> bool {
    r.iter().enumerate().all(|(i, a)| {
        r[..=i].iter().enumerate().all(|(j, b)| {
            (k::dot(a, b) - f64::from(i == j)).abs() <= ROT_TOL
        })
    })
}

impl HalfspaceBound {
    /// Each derivative differs from its average by at most M2/2. Keep
    /// intervals touching the clear threshold on the chronological sweep:
    /// independent joint rounding can reverse the sampled depth there even
    /// when the ideal affine step is monotonically retreating.
    pub(super) fn proves_retreat(&self, d0: f64, d1: f64, tol: f64) -> bool {
        let pad = self.total_pad(d0, d1);
        pad < tol
            && (d1 - pad).next_down() > k::WORKSPACE_EPS
            && (d0 - d1).next_down() >= (0.5 * self.curvature + pad).next_up()
    }

    fn total_pad(&self, d0: f64, d1: f64) -> f64 {
        (self.pad + (8.0 * f64::EPSILON * d0.abs().max(d1.abs()))).next_up()
    }

    /// For a rigidly attached point the mixed partial is
    /// z_prox × (z_dist × (p − o_dist)), times both angular gains.
    /// Along the step, |depth''| <= M2. The chord of endpoint depths
    /// plus M2*t*(1-t)/2 also bounds the maximum of two capsule endpoints.
    /// Its peak is the larger endpoint plus (M2/2 - |d1-d0|)^2/(2*M2)
    /// if |d1-d0| < M2/2, and the larger endpoint otherwise.
    pub(super) fn peak(&self, d0: f64, d1: f64) -> f64 {
        if !d0.is_finite() || !d1.is_finite() { return f64::INFINITY; }
        let gap = (d1 - d0).abs().next_down().max(0.0);
        let slack = (0.5 * self.curvature - gap).next_up();
        let bump = if gap < 0.5 * self.curvature {
            (slack * (slack / (2.0 * self.curvature)).next_up()).next_up()
        } else {
            0.0
        };
        let depth = d0.max(d1);
        let pad = self.total_pad(d0, d1);
        ((depth + bump).next_up() + pad).next_up()
    }
}

#[cfg(test)]
#[path = "../../tests/model/halfspace.rs"]
mod tests;
