use super::*;
use super::halfspace::LinearStep;

struct SplitWitness {
    slot: usize,
    depth: f64,
    min_depth: f64,
    keepout_unresolved: bool,
}

impl WorkspaceEvaluator<'_> {
    #[allow(clippy::too_many_arguments)]
    fn interval_needs_split_slice_rt(
        &self,
        c0: &[f64],
        c1: &[f64],
        min_depths: &[f64],
        tr: &[f64],
        arm_dof: usize,
        geom_bounds: &mut [f64],
        phase: &'static str,
        linear: Option<(&LinearStep<'_>, f64)>,
        seek_keepout: bool,
    ) -> Result<Option<SplitWitness>, WorkspaceFailureRt> {
        if geom_bounds.len() < self.num_geoms {
            return Err(WorkspaceFailureRt {
                kind: WorkspaceFailureKindRt::Invalid("geom_bounds scratch undersized"),
                phase,
            });
        }
        let bounds = &mut geom_bounds[..self.num_geoms];
        for (g, b) in bounds.iter_mut().enumerate() {
            let v = self.geom_bound(g, tr, arm_dof);
            if !v.is_finite() {
                return Err(WorkspaceFailureRt {
                    kind: WorkspaceFailureKindRt::Invalid("non-finite joint travel bound"),
                    phase,
                });
            }
            *b = v;
        }
        let mut last_geom = None;
        let mut halfspace = None;
        let mut first_failure = None;
        let geom_slots = self.num_geoms * self.slots_per_geom;
        let seek_keepout = seek_keepout && self.slots_per_geom > 7;
        for slot in 0..self.total_slots {
            // Once the first obstruction is known, only a later keep-out
            // slot can change this interval's budget.
            if first_failure.is_some() {
                if slot >= geom_slots {
                    break;
                }
                if slot % self.slots_per_geom < 7 {
                    continue;
                }
            }
            let l_g = if slot >= self.self_collision_slot_start {
                let pi = slot - self.self_collision_slot_start;
                let Some((_, _, reach)) = &self.self_pairs[pi] else {
                    return Err(WorkspaceFailureRt {
                        kind: WorkspaceFailureKindRt::InvalidSelfPair(pi),
                        phase,
                    });
                };
                let v: f64 = tr.iter().take(arm_dof).zip(reach).map(|(d, r)| d * r).sum();
                if !v.is_finite() {
                    return Err(WorkspaceFailureRt {
                        kind: WorkspaceFailureKindRt::Invalid("non-finite joint travel bound"),
                        phase,
                    });
                }
                v
            } else {
                bounds[self.slot_geom(slot)]
            };
            if l_g <= 0.0 {
                continue;
            }
            let min_d = min_depths[slot];
            let allowed = if min_d <= k::WORKSPACE_EPS {
                k::WORKSPACE_EPS
            } else {
                min_d + self.slot_escape_tol(slot)
            };
            let mut d_max = 0.5 * (l_g - c0[slot] - c1[slot]);
            if d_max <= allowed {
                continue;
            }
            if let Some((step, width)) = linear {
                if slot < self.num_geoms * self.slots_per_geom && slot % self.slots_per_geom < 7 {
                    let geom = self.slot_geom(slot);
                    if last_geom != Some(geom) {
                        halfspace = step.geometry_bound(self, geom, width);
                        last_geom = Some(geom);
                    }
                    if let Some(bound) = &halfspace {
                        let d0 = -c0[slot];
                        let d1 = -c1[slot];
                        let peak = bound.peak(d0, d1);
                        if peak <= k::WORKSPACE_EPS
                            || (geom < self.num_end_pts
                                && bound.proves_retreat(d0, d1, self.slot_escape_tol(slot)))
                        {
                            d_max = d_max.min(peak);
                        }
                    }
                }
            }
            if d_max > allowed {
                let keepout = slot < geom_slots && slot % self.slots_per_geom >= 7;
                let witness = first_failure.get_or_insert(SplitWitness {
                    slot, depth: d_max, min_depth: min_d, keepout_unresolved: keepout,
                });
                if !seek_keepout || keepout || slot >= geom_slots {
                    witness.keepout_unresolved = keepout;
                    return Ok(first_failure);
                }
            }
        }
        Ok(first_failure)
    }

    /// Zero-allocation adaptive linear-step sweep for `armd-control` using pre-sized scratch
    /// buffers from [`EvalBufs`]. Charges endpoint FK `b` against `remaining_budget` BEFORE
    /// evaluating `b` (V3).
    #[allow(clippy::too_many_arguments)]
    pub fn sweep_linear_step_rt(
        &self, a: &[f32], b: &[f32], c_a: &[f64], min_depths: &mut [f64],
        remaining_budget: &mut usize, max_budget: usize, endpoint_phase: &'static str, sweep_phase: &'static str,
        scratch_c1: &mut [f64], scratch_cm: &mut [f64], sweep_slab: &mut [f64],
        sweep_stack: &mut Vec<(f64, usize, f64, usize)>, sweep_free: &mut Vec<usize>,
        geom_bounds: &mut [f64], world_caps: &mut Vec<([f64; 3], [f64; 3], f64)>,
    ) -> Result<(), WorkspaceFailureRt> {
        if *remaining_budget == 0 {
            return Err(WorkspaceFailureRt {
                kind: WorkspaceFailureKindRt::BudgetExceeded { max_budget, slot: None, start_outside: Self::any_outside(&min_depths[..self.total_slots]) },
                phase: endpoint_phase,
            });
        }
        let mut budget = SweepBudget::fixed(*remaining_budget, max_budget);
        budget.charge(false);
        let result = self.sweep_linear_step_rt_with_c1(
            a, b, c_a, min_depths, &mut budget, endpoint_phase, sweep_phase, false,
            scratch_c1, scratch_cm, sweep_slab, sweep_stack, sweep_free, geom_bounds, world_caps,
        );
        *remaining_budget -= budget.charged();
        result
    }

    #[allow(clippy::too_many_arguments)]
    pub(crate) fn sweep_linear_step_rt_with_c1(
        &self, a: &[f32], b: &[f32], c_a: &[f64], min_depths: &mut [f64],
        budget: &mut SweepBudget, endpoint_phase: &'static str, sweep_phase: &'static str,
        reuse_c1: bool, scratch_c1: &mut [f64], scratch_cm: &mut [f64], sweep_slab: &mut [f64],
        sweep_stack: &mut Vec<(f64, usize, f64, usize)>, sweep_free: &mut Vec<usize>,
        geom_bounds: &mut [f64], world_caps: &mut Vec<([f64; 3], [f64; 3], f64)>,
    ) -> Result<(), WorkspaceFailureRt> {
        let n = self.total_slots;
        let start_outside = Self::any_outside(&min_depths[..n]);
        if !reuse_c1 {
            self.eval_into_slice_rt(b, scratch_c1, world_caps, endpoint_phase)?;
        }
        self.check_readonly_slice_rt_ctx(scratch_c1, min_depths, endpoint_phase, start_outside)?;

        let dof = a.len().min(b.len()).min(MAX_CHAIN_JOINTS);
        let arm_dof = self.model.arm_dof().min(dof);
        let linear = LinearStep::new(a, b, arm_dof);
        let mut full_tr = [0.0f64; MAX_CHAIN_JOINTS];
        for j in 0..arm_dof { full_tr[j] = f64::from((b[j] - a[j]).abs()); }
        let Some(SplitWitness { slot: first_slot, keepout_unresolved: keepout, .. }) = self.interval_needs_split_slice_rt(c_a, scratch_c1, min_depths, &full_tr[..arm_dof], arm_dof, geom_bounds, sweep_phase, Some((&linear, 1.0)), budget.needs_keepout_witness())? else {
            self.check_and_advance_slice_rt_ctx(scratch_c1, min_depths, endpoint_phase, start_outside)?;
            return Ok(());
        };
        #[cfg(all(feature = "testing", not(target_arch = "wasm32")))]
        let _sweep_timing = super::bench_timing::begin_sweep();
        let pool_slots = sweep_slab.len().checked_div(n).unwrap_or(0).min(sweep_free.capacity());
        if pool_slots < 2 || sweep_stack.capacity() == 0 {
            return Err(WorkspaceFailureRt { kind: WorkspaceFailureKindRt::BudgetExceeded { max_budget: budget.cap(keepout), slot: Some(first_slot), start_outside }, phase: sweep_phase });
        }
        sweep_stack.clear();
        sweep_free.clear();
        for idx in (0..pool_slots).rev() { sweep_free.push(idx); }
        let (idx_a, idx_b) = (sweep_free.pop().unwrap(), sweep_free.pop().unwrap());
        sweep_slab[idx_a * n..(idx_a + 1) * n].copy_from_slice(&c_a[..n]);
        sweep_slab[idx_b * n..(idx_b + 1) * n].copy_from_slice(&scratch_c1[..n]);
        sweep_stack.push((0.0, idx_a, 1.0, idx_b));
        let (mut qm_buf, mut tr_buf) = ([0.0f32; MAX_CHAIN_JOINTS], [0.0f64; MAX_CHAIN_JOINTS]);
        while let Some((t0, i0, t1, i1)) = sweep_stack.pop() {
            let dt = t1 - t0;
            for j in 0..arm_dof { tr_buf[j] = full_tr[j] * dt; }
            let failing = {
                let (s0, s1) = (&sweep_slab[i0 * n..(i0 + 1) * n], &sweep_slab[i1 * n..(i1 + 1) * n]);
                self.interval_needs_split_slice_rt(s0, s1, min_depths, &tr_buf[..arm_dof], arm_dof, geom_bounds, sweep_phase, Some((&linear, dt)), budget.needs_keepout_witness())?
            };
            let Some(SplitWitness { slot, depth: d_max, min_depth: min_d, keepout_unresolved: keepout }) = failing else {
                let ph = if (t1 - 1.0).abs() < 1e-12 { endpoint_phase } else { sweep_phase };
                self.check_and_advance_slice_rt_ctx(&sweep_slab[i1 * n..(i1 + 1) * n], min_depths, ph, start_outside)?;
                sweep_free.push(i0);
                sweep_free.push(i1);
                continue;
            };
            if dt <= 1e-9 {
                return Err(WorkspaceFailureRt { kind: WorkspaceFailureKindRt::Constraint { slot, clr: -d_max, depth: d_max, min_d, start_outside, conservative_bound: true }, phase: sweep_phase });
            }
            if sweep_free.len() < 2 || sweep_stack.len() + 2 > sweep_stack.capacity() || !budget.charge(keepout) {
                return Err(WorkspaceFailureRt { kind: WorkspaceFailureKindRt::BudgetExceeded { max_budget: budget.cap(keepout), slot: Some(slot), start_outside }, phase: sweep_phase });
            }
            let tm = 0.5 * (t0 + t1);
            let tm32 = tm as f32;
            for j in 0..dof { qm_buf[j] = a[j] + tm32 * (b[j] - a[j]); }
            self.eval_into_slice_rt(&qm_buf[..dof], scratch_cm, world_caps, sweep_phase)?;
            self.check_readonly_slice_rt_ctx(scratch_cm, min_depths, sweep_phase, start_outside)?;
            let (im1, im2) = (sweep_free.pop().unwrap(), sweep_free.pop().unwrap());
            sweep_slab[im1 * n..(im1 + 1) * n].copy_from_slice(&scratch_cm[..n]);
            sweep_slab[im2 * n..(im2 + 1) * n].copy_from_slice(&scratch_cm[..n]);
            sweep_stack.push((tm, im1, t1, i1));
            sweep_stack.push((t0, i0, tm, im2));
        }
        Ok(())
    }

    pub fn describe_failure(&self, slot: usize, clr: f64, depth: f64, min_d: f64, phase: &str) -> WorkspaceFailure {
        self.describe_failure_with_context(slot, clr, depth, min_d, phase, min_d > k::WORKSPACE_EPS)
    }

    pub fn describe_failure_with_context(&self, slot: usize, clr: f64, depth: f64, min_d: f64, phase: &str, start_outside: bool) -> WorkspaceFailure {
        self.describe_failure_inner(slot, clr, depth, min_d, phase, start_outside, false)
    }

    pub(super) fn describe_failure_inner(&self, slot: usize, clr: f64, depth: f64, min_d: f64, phase: &str, start_outside: bool, conservative_bound: bool) -> WorkspaceFailure {
        let (point, cid, limit, gid, _, value, bound) = self.slot_meta_bounded(slot, clr, depth);
        let mut reason = String::new();
        WorkspaceFailure::write_witness(&mut reason, WorkspaceWitness::Constraint {
            cid: cid.as_str(), gid: gid.as_str(), limit: limit.as_str(), value, bound, prev_depth: min_d, depth, start_outside, conservative_bound,
        });
        WorkspaceFailure {
            point, limit: limit.as_str().to_string(), value, bound,
            detail: Box::new(k::WorkspaceViolationDetail {
                constraint_id: Some(cid.as_str().to_string()), geometry_id: Some(gid.as_str().to_string()),
                violation_phase: Some(phase.into()), reason: Some(reason),
            }),
            return_witness: None,
        }
    }

    /// Initialize `min_depths` from `start` clearances.
    pub fn init_min_depths(&self, clr: &k::SlotBuf) -> k::SlotBuf {
        let mut min_depths = self.alloc_buf();
        for (dst, &c) in min_depths.as_mut_slice().iter_mut().zip(clr.as_slice()) {
            *dst = if c.is_nan() { f64::NAN } else { (-c).max(0.0) };
        }
        min_depths
    }

    /// Check `clr` against `min_depths`, returning the first failing constraint or updating `min_depths`.
    pub fn check_and_advance(&self, clr: &k::SlotBuf, min_depths: &mut k::SlotBuf, phase: &str) -> Result<(), WorkspaceFailure> {
        let start_outside = Self::any_outside(min_depths.as_slice());
        self.check_and_advance_with_start_outside(clr, min_depths, phase, start_outside)
    }

    pub fn check_and_advance_with_start_outside(&self, clr: &k::SlotBuf, min_depths: &mut k::SlotBuf, phase: &str, start_outside: bool) -> Result<(), WorkspaceFailure> {
        let cs = clr.as_slice();
        if let Some((slot, depth, min_d, _)) = k::first_workspace_rejection_with_slot_tol(cs, min_depths.as_slice(), |s| self.slot_escape_tol(s)) {
            return Err(self.describe_failure_with_context(slot, cs[slot], depth, min_d, phase, start_outside));
        }
        k::advance_min_depths(cs, min_depths.as_mut_slice());
        Ok(())
    }

    /// True when every configured link capsule resolves to a known frame (zero-alloc RT precheck).
    pub fn capsules_valid(&self) -> bool {
        self.capsules.iter().all(|(fr_opt, _, _, _)| fr_opt.is_some())
    }

    /// Zero-allocation variant of [`Self::check_and_advance`]: returns `false` if any workspace
    /// constraint is rejected, otherwise advances `min_depths` and returns `true`.
    pub fn check_and_advance_rt(&self, clr: &k::SlotBuf, min_depths: &mut k::SlotBuf) -> bool {
        let cs = clr.as_slice();
        if k::first_workspace_rejection_with_slot_tol(cs, min_depths.as_slice(), |s| self.slot_escape_tol(s)).is_some() {
            return false;
        }
        k::advance_min_depths(cs, min_depths.as_mut_slice());
        true
    }

    /// Check `clr` against `min_depths` without mutating `min_depths`.
    pub fn check_readonly(&self, clr: &k::SlotBuf, min_depths: &k::SlotBuf, phase: &str) -> Result<(), WorkspaceFailure> {
        let start_outside = Self::any_outside(min_depths.as_slice());
        self.check_readonly_with_start_outside(clr, min_depths, phase, start_outside)
    }

    fn check_readonly_with_start_outside(&self, clr: &k::SlotBuf, min_depths: &k::SlotBuf, phase: &str, start_outside: bool) -> Result<(), WorkspaceFailure> {
        let cs = clr.as_slice();
        if let Some((slot, depth, min_d, _)) = k::first_workspace_rejection_with_slot_tol(cs, min_depths.as_slice(), |s| self.slot_escape_tol(s)) {
            return Err(self.describe_failure_with_context(slot, cs[slot], depth, min_d, phase, start_outside));
        }
        Ok(())
    }

    /// Conservative check of whether interval `[0, 1]` with endpoint clearances `c0, c1` and
    /// per-joint travel `tr` can exceed `min_depths` on any slot.
    /// Returns the first slot that cannot be proven safe, optionally seeking a keep-out witness.
    fn interval_needs_split(
        &self,
        c0: &k::SlotBuf,
        c1: &k::SlotBuf,
        min_depths: &k::SlotBuf,
        tr: &[f64],
        arm_dof: usize,
        linear: Option<(&LinearStep<'_>, f64)>,
        seek_keepout: bool,
    ) -> Result<Option<SplitWitness>, WorkspaceFailure> {
        let mut geom_bounds = [0.0f64; 48];
        let mut heap_bounds = Vec::new();
        let bounds: &mut [f64] = if self.num_geoms <= geom_bounds.len() {
            &mut geom_bounds[..self.num_geoms]
        } else {
            heap_bounds.resize(self.num_geoms, 0.0);
            &mut heap_bounds
        };
        self.interval_needs_split_slice_rt(
            c0.as_slice(), c1.as_slice(), min_depths.as_slice(), tr, arm_dof, bounds,
            "sweep", linear, seek_keepout,
        ).map_err(|e| match e.kind {
            WorkspaceFailureKindRt::InvalidSelfPair(_) => WorkspaceFailure::invalid("sweep", "invalid self-collision pair"),
            WorkspaceFailureKindRt::Invalid(reason) => WorkspaceFailure::invalid("sweep", reason),
            _ => unreachable!("interval check returns only invalid-input failures"),
        })
    }

    pub(super) fn budget_failure(&self, max_budget: usize, phase: &str, slot: Option<usize>, start_outside: bool) -> WorkspaceFailure {
        let meta = slot.map(|s| self.slot_meta_bounded(s, 0.0, 0.0));
        let (point, cid, gid, ko) = (meta.as_ref().map_or(0, |m| m.0), meta.as_ref().map(|m| m.1.as_str()), meta.as_ref().map(|m| m.3.as_str()), meta.as_ref().and_then(|m| m.4));
        let mut reason = String::new();
        WorkspaceFailure::write_witness(&mut reason, WorkspaceWitness::SweepBudget { max_budget, blocking_cid: cid, blocking_gid: gid, keepout_name: ko, start_outside });
        WorkspaceFailure {
            point, limit: "sweep_budget".into(), value: 0.0, bound: k::WORKSPACE_EPS,
            detail: Box::new(k::WorkspaceViolationDetail {
                constraint_id: Some("sweep_budget".into()), geometry_id: Some(gid.unwrap_or("end_origin").into()),
                violation_phase: Some(phase.into()), reason: Some(reason),
            }),
            return_witness: None,
        }
    }

    /// Verify a linear joint-space step `a -> b`, given `a`'s clearances `c_a` and running
    /// `min_depths`. Zero heap allocations when no subdivision is needed.
    /// Returns `(c_b)` on success and advances `min_depths` through `b`.
    pub fn sweep_linear_step(
        &self,
        a: &[f32],
        b: &[f32],
        c_a: &k::SlotBuf,
        min_depths: &mut k::SlotBuf,
        remaining_budget: &mut usize,
        max_budget: usize,
        endpoint_phase: &str,
        sweep_phase: &str,
    ) -> Result<k::SlotBuf, (f64, WorkspaceFailure)> {
        let start_outside = Self::any_outside(min_depths.as_slice());
        self.sweep_linear_step_with_start_outside(a, b, c_a, min_depths, remaining_budget, max_budget, endpoint_phase, sweep_phase, start_outside)
    }

    #[allow(clippy::too_many_arguments)]
    pub fn sweep_linear_step_with_start_outside(
        &self,
        a: &[f32],
        b: &[f32],
        c_a: &k::SlotBuf,
        min_depths: &mut k::SlotBuf,
        remaining_budget: &mut usize,
        max_budget: usize,
        endpoint_phase: &str,
        sweep_phase: &str,
        start_outside: bool,
    ) -> Result<k::SlotBuf, (f64, WorkspaceFailure)> {
        let mut budget = SweepBudget::fixed(*remaining_budget, max_budget);
        let result = self.sweep_linear_step_budgeted(
            a, b, c_a, min_depths, &mut budget, endpoint_phase, sweep_phase, Some(start_outside),
        );
        *remaining_budget -= budget.charged();
        result
    }

    #[allow(clippy::too_many_arguments)]
    pub(crate) fn sweep_linear_step_budgeted(
        &self, a: &[f32], b: &[f32], c_a: &k::SlotBuf, min_depths: &mut k::SlotBuf,
        budget: &mut SweepBudget, endpoint_phase: &str, sweep_phase: &str, start_outside: Option<bool>,
    ) -> Result<k::SlotBuf, (f64, WorkspaceFailure)> {
        let start_outside = start_outside.unwrap_or_else(|| Self::any_outside(min_depths.as_slice()));
        let mut c_b = self.alloc_buf();
        self.eval_into(b, &mut c_b, endpoint_phase).map_err(|e| (1.0, e))?;
        self.check_readonly_with_start_outside(&c_b, min_depths, endpoint_phase, start_outside).map_err(|e| (1.0, e))?;

        let dof = a.len().min(b.len()).min(MAX_CHAIN_JOINTS);
        let arm_dof = self.model.arm_dof().min(dof);
        let linear = LinearStep::new(a, b, arm_dof);
        let mut full_tr = [0.0f64; MAX_CHAIN_JOINTS];
        for j in 0..arm_dof {
            full_tr[j] = f64::from((b[j] - a[j]).abs());
        }
        if self
            .interval_needs_split(c_a, &c_b, min_depths, &full_tr[..arm_dof], arm_dof, Some((&linear, 1.0)), false)
            .map_err(|e| (1.0, e.with_phase(sweep_phase)))?
            .is_none()
        {
            self.check_and_advance_with_start_outside(&c_b, min_depths, endpoint_phase, start_outside).map_err(|e| (1.0, e))?;
            return Ok(c_b);
        }

        let mut stack: Vec<(f64, k::SlotBuf, f64, k::SlotBuf)> = Vec::new();
        stack.push((0.0, c_a.clone(), 1.0, c_b.clone()));
        let mut qm_buf = [0.0f32; MAX_CHAIN_JOINTS];
        let mut tr_buf = [0.0f64; MAX_CHAIN_JOINTS];
        while let Some((t0, c0, t1, c1)) = stack.pop() {
            let dt = t1 - t0;
            for j in 0..arm_dof {
                tr_buf[j] = full_tr[j] * dt;
            }
            let failing = self
                .interval_needs_split(&c0, &c1, min_depths, &tr_buf[..arm_dof], arm_dof, Some((&linear, dt)), budget.needs_keepout_witness())
                .map_err(|e| (t0, e.with_phase(sweep_phase)))?;
            let Some(SplitWitness { slot, depth: d_max, min_depth: min_d, keepout_unresolved: keepout }) = failing else {
                let ph = if (t1 - 1.0).abs() < 1e-12 { endpoint_phase } else { sweep_phase };
                self.check_and_advance_with_start_outside(&c1, min_depths, ph, start_outside).map_err(|e| (t1, e))?;
                continue;
            };
            if dt <= 1e-9 {
                return Err((t0, self.describe_failure_inner(slot, -d_max, d_max, min_d, sweep_phase, start_outside, true)));
            }
            if !budget.charge(keepout) {
                return Err((t0, self.budget_failure(budget.cap(keepout), sweep_phase, Some(slot), start_outside)));
            }
            let tm = 0.5 * (t0 + t1);
            let tm32 = tm as f32;
            for j in 0..dof {
                qm_buf[j] = a[j] + tm32 * (b[j] - a[j]);
            }
            let mut cm = self.alloc_buf();
            self.eval_into(&qm_buf[..dof], &mut cm, sweep_phase).map_err(|e| (tm, e))?;
            self.check_readonly_with_start_outside(&cm, min_depths, sweep_phase, start_outside).map_err(|e| (tm, e))?;
            stack.push((tm, cm.clone(), t1, c1));
            stack.push((t0, c0, tm, cm));
        }
        Ok(c_b)
    }

    /// Zero-allocation RT clearance evaluation into a stack-backed [`k::SlotBuf`].
    ///
    /// Returns `Copy` [`WorkspaceFailureRt`] rejection details (never heap-allocates on failure).
    /// Zero heap allocations when `self.capsules.len() <= MAX_LINK_CAPSULES` and
    /// `self.total_slots <= k::MAX_STACK_WORKSPACE_SLOTS`.
    pub fn eval_into_slotbuf_rt(
        &self,
        q: &[f32],
        out: &mut k::SlotBuf,
        phase: &'static str,
    ) -> Result<(), WorkspaceFailureRt> {
        let mut empty_caps = Vec::new();
        self.eval_into_slice_rt(q, out.as_mut_slice(), &mut empty_caps, phase)
    }

    /// Zero-allocation RT counterpart to [`Self::sweep_linear_step`] using a fixed-capacity
    /// subdivision stack ([`RtSweepStack`]) and `Copy` [`WorkspaceFailureRt`] rejection details.
    ///
    /// Preserves exact chronological DFS subdivision order, exact FK evaluation count (popping a
    /// pending right interval restores its cached clearance with zero extra FK evaluations), and
    /// exact budget accounting of [`Self::sweep_linear_step`] with zero heap allocations for any
    /// `<= k::MAX_STACK_WORKSPACE_SLOTS` workspace (`num_geoms <= 64`,
    /// `capsules.len() <= MAX_LINK_CAPSULES`), on both passing and failing paths.
    #[allow(clippy::too_many_arguments)]
    pub fn sweep_linear_step_slotbuf_rt(
        &self,
        a: &[f32],
        b: &[f32],
        c_a: &k::SlotBuf,
        min_depths: &mut k::SlotBuf,
        remaining_budget: &mut usize,
        max_budget: usize,
        endpoint_phase: &'static str,
        sweep_phase: &'static str,
        stack: &mut RtSweepStack,
    ) -> Result<k::SlotBuf, (f64, WorkspaceFailureRt)> {
        const MAX_INLINE_GEOMS: usize = 64;

        let n = self.total_slots;
        if n > k::MAX_STACK_WORKSPACE_SLOTS {
            return Err((0.0, WorkspaceFailureRt { kind: WorkspaceFailureKindRt::Invalid("workspace exceeds inline RT slot capacity"), phase: sweep_phase }));
        }
        let start_outside = Self::any_outside(min_depths.as_slice());
        let (mut c_b, mut empty_caps) = (self.alloc_buf(), Vec::new());
        self.eval_into_slice_rt(b, c_b.as_mut_slice(), &mut empty_caps, endpoint_phase).map_err(|e| (1.0, e))?;
        self.check_readonly_slice_rt_ctx(c_b.as_slice(), min_depths.as_slice(), endpoint_phase, start_outside).map_err(|e| (1.0, e))?;
        let dof = a.len().min(b.len()).min(MAX_CHAIN_JOINTS);
        let arm_dof = self.model.arm_dof().min(dof);
        let linear = LinearStep::new(a, b, arm_dof);
        let mut full_tr = [0.0f64; MAX_CHAIN_JOINTS];
        for j in 0..arm_dof { full_tr[j] = f64::from((b[j] - a[j]).abs()); }
        let mut geom_bounds = [0.0f64; MAX_INLINE_GEOMS];
        if self.interval_needs_split_slice_rt(c_a.as_slice(), c_b.as_slice(), min_depths.as_slice(), &full_tr[..arm_dof], arm_dof, &mut geom_bounds, sweep_phase, Some((&linear, 1.0)), false).map_err(|e| (1.0, e))?.is_none() {
            self.check_and_advance_slice_rt_ctx(c_b.as_slice(), min_depths.as_mut_slice(), endpoint_phase, start_outside).map_err(|e| (1.0, e))?;
            return Ok(c_b);
        }
        let (mut sp, mut cur_t0, mut cur_t1) = (0usize, 0.0f64, 1.0f64);
        let (mut c_prev, mut c_next, mut c_mid) = (c_a.clone(), c_b.clone(), self.alloc_buf());
        let (mut qm_buf, mut tr_buf) = ([0.0f32; MAX_CHAIN_JOINTS], [0.0f64; MAX_CHAIN_JOINTS]);
        loop {
            let dt = cur_t1 - cur_t0;
            for j in 0..arm_dof { tr_buf[j] = full_tr[j] * dt; }
            let failing = self.interval_needs_split_slice_rt(c_prev.as_slice(), c_next.as_slice(), min_depths.as_slice(), &tr_buf[..arm_dof], arm_dof, &mut geom_bounds, sweep_phase, Some((&linear, dt)), false).map_err(|e| (cur_t0, e))?;
            let Some(SplitWitness { slot, depth: d_max, min_depth: min_d, .. }) = failing else {
                let ph = if (cur_t1 - 1.0).abs() < 1e-12 { endpoint_phase } else { sweep_phase };
                self.check_and_advance_slice_rt_ctx(c_next.as_slice(), min_depths.as_mut_slice(), ph, start_outside).map_err(|e| (cur_t1, e))?;
                if sp == 0 { break; }
                std::mem::swap(&mut c_prev, &mut c_next);
                sp -= 1;
                let (nt0, nt1) = stack.t[sp];
                cur_t0 = nt0;
                cur_t1 = nt1;
                c_next.as_mut_slice()[..n].copy_from_slice(&stack.c1[sp][..n]);
                continue;
            };
            if dt <= 1e-9 {
                return Err((cur_t0, WorkspaceFailureRt { kind: WorkspaceFailureKindRt::Constraint { slot, clr: -d_max, depth: d_max, min_d, start_outside, conservative_bound: true }, phase: sweep_phase }));
            }
            if *remaining_budget == 0 || sp >= RT_SWEEP_MAX_DEPTH {
                return Err((cur_t0, WorkspaceFailureRt { kind: WorkspaceFailureKindRt::BudgetExceeded { max_budget, slot: Some(slot), start_outside }, phase: sweep_phase }));
            }
            *remaining_budget -= 1;
            let tm = 0.5 * (cur_t0 + cur_t1);
            let tm32 = tm as f32;
            for j in 0..dof { qm_buf[j] = a[j] + tm32 * (b[j] - a[j]); }
            self.eval_into_slice_rt(&qm_buf[..dof], c_mid.as_mut_slice(), &mut empty_caps, sweep_phase).map_err(|e| (tm, e))?;
            self.check_readonly_slice_rt_ctx(c_mid.as_slice(), min_depths.as_slice(), sweep_phase, start_outside).map_err(|e| (tm, e))?;
            stack.t[sp] = (tm, cur_t1);
            stack.c1[sp][..n].copy_from_slice(&c_next.as_slice()[..n]);
            sp += 1;
            cur_t1 = tm;
            std::mem::swap(&mut c_next, &mut c_mid);
        }
        Ok(c_b)
    }

    /// Chronological adaptive sweep over `knots` with path sampler `at(t)` and joint travel
    /// bound `travel(t0, t1)`. Returns all evaluated samples in ascending time order.
    pub fn sweep_knots(
        &self,
        at: &dyn Fn(f64) -> Vec<f32>,
        travel: &dyn Fn(f64, f64) -> Vec<f64>,
        knots: &[f64],
        budget: usize,
        phase: &str,
    ) -> Result<Vec<Vec<f32>>, WorkspaceFailure> {
        self.sweep_knots_from_measured(None, at, travel, knots, budget, phase)
    }

    /// [`Self::sweep_knots`] starting from `measured` when it differs from `at(knots[0])`,
    /// certifying `measured -> at(knots[0])` and enforcing the terminal return rule against `measured`.
    pub fn sweep_knots_from_measured(
        &self,
        measured: Option<&[f32]>,
        at: &dyn Fn(f64) -> Vec<f32>,
        travel: &dyn Fn(f64, f64) -> Vec<f64>,
        knots: &[f64],
        budget: usize,
        phase: &str,
    ) -> Result<Vec<Vec<f32>>, WorkspaceFailure> {
        let Some(&t_start) = knots.first() else {
            return Err(WorkspaceFailure::invalid(phase, "empty knot list"));
        };
        let arm_dof = self.model.arm_dof();
        let first = at(t_start);
        let mut evals = 0usize;
        let (mut c_prev, start_depths, mut min_depths, start_outside) =
            if let Some(m) = Self::valid_distinct_measured(measured, &first) {
                let mut cm = self.alloc_buf();
                self.eval_into(m, &mut cm, phase)?;
                let sd = self.init_min_depths(&cm);
                let mut md = sd.clone();
                let so = Self::any_outside(sd.as_slice());
                let mut rem = budget;
                let c0 = self.sweep_linear_step_with_start_outside(m, &first, &cm, &mut md, &mut rem, budget, phase, phase, so)
                    .map_err(|(_, e)| e)?;
                evals = budget - rem;
                (c0, sd, md, so)
            } else {
                let mut c0 = self.alloc_buf();
                self.eval_into(&first, &mut c0, phase)?;
                let sd = self.init_min_depths(&c0);
                let so = Self::any_outside(sd.as_slice());
                (c0, sd.clone(), sd, so)
            };
        let mut samples = vec![first];
        let mut t_prev = t_start;
        let mut stack: Vec<(f64, k::SlotBuf, f64, k::SlotBuf, Option<Vec<f32>>)> = Vec::new();
        for (knot_idx, &t_next) in knots[1..].iter().enumerate() {
            let q_next = at(t_next);
            let mut c_next = self.alloc_buf();
            self.eval_into(&q_next, &mut c_next, phase)?;
            self.check_readonly_with_start_outside(&c_next, &min_depths, phase, start_outside)?;
            stack.push((t_prev, c_prev, t_next, c_next.clone(), Some(q_next)));
            while let Some((t0, c0, t1, c1, q1_opt)) = stack.pop() {
                let tr = travel(t0, t1);
                if tr.len() < arm_dof { return Err(WorkspaceFailure::invalid(phase, "short travel bound")); }
                let Some(SplitWitness { slot, depth: d_max, min_depth: min_d, .. }) = self.interval_needs_split(&c0, &c1, &min_depths, &tr, arm_dof, None, false)? else {
                    self.check_and_advance_with_start_outside(&c1, &mut min_depths, phase, start_outside)?;
                    if let Some(q1) = q1_opt { samples.push(q1); }
                    continue;
                };
                if t1 - t0 <= 1e-9 { return Err(self.describe_failure_inner(slot, -d_max, d_max, min_d, phase, start_outside, true)); }
                if evals >= budget {
                    let mut c_rem = self.alloc_buf();
                    for &t_rem in &knots[knot_idx + 2..] {
                        self.eval_into(&at(t_rem), &mut c_rem, phase)?;
                        self.check_readonly_with_start_outside(&c_rem, &start_depths, phase, start_outside)?;
                    }
                    return Err(self.budget_failure(budget, phase, Some(slot), start_outside));
                }
                evals += 1;
                let tm = 0.5 * (t0 + t1);
                let qm = at(tm);
                let mut cm = self.alloc_buf();
                self.eval_into(&qm, &mut cm, phase)?;
                self.check_readonly_with_start_outside(&cm, &min_depths, phase, start_outside)?;
                stack.push((tm, cm.clone(), t1, c1, q1_opt));
                stack.push((t0, c0, tm, cm, Some(qm)));
            }
            t_prev = t_next;
            c_prev = c_next;
        }
        self.check_terminal_progress(start_depths.as_slice(), c_prev.as_slice(), phase)?;
        Ok(samples)
    }

    /// Zero-allocation chronological adaptive sweep of a [`crate::trajectory::MultiJointQuinticTrajectory`]
    /// over 21 uniform knots (`0..=20`), matching [`Self::sweep_knots`] + terminal return check.
    pub fn check_quintic_inline(
        &self,
        traj: &crate::trajectory::MultiJointQuinticTrajectory,
        budget: usize,
        phase: &str,
    ) -> Result<(), WorkspaceFailure> {
        self.check_quintic_inline_from_measured(None, traj, budget, phase)
    }

    /// [`Self::check_quintic_inline`] starting from `measured` when it differs from `traj(0)`.
    pub fn check_quintic_inline_from_measured(
        &self,
        measured: Option<&[f32]>,
        traj: &crate::trajectory::MultiJointQuinticTrajectory,
        budget: usize,
        phase: &str,
    ) -> Result<(), WorkspaceFailure> {
        const KNOTS: usize = 20;
        const MAX_DEPTH: usize = 64;
        let (dof, arm_dof) = (traj.polynomials.len(), self.model.arm_dof());
        if dof > crate::trajectory::INLINE_POLYS || arm_dof > MAX_CHAIN_JOINTS {
            return Err(WorkspaceFailure::invalid(phase, "dof exceeds inline sweep capacity"));
        }
        let mut q_buf = [0.0f32; crate::trajectory::INLINE_POLYS];
        let mut tr_buf = [0.0f64; MAX_CHAIN_JOINTS];
        traj.sample_positions_into(0.0, &mut q_buf[..dof]);
        let mut evals = 0usize;
        let (mut c_prev, start_depths, mut min_depths, start_outside) =
            if let Some(m) = Self::valid_distinct_measured(measured, &q_buf[..dof]) {
                let mut cm = self.alloc_buf();
                self.eval_into(m, &mut cm, phase)?;
                let sd = self.init_min_depths(&cm);
                let mut md = sd.clone();
                let so = Self::any_outside(sd.as_slice());
                let mut rem = budget;
                let c0 = self.sweep_linear_step_with_start_outside(m, &q_buf[..dof], &cm, &mut md, &mut rem, budget, phase, phase, so)
                    .map_err(|(_, e)| e)?;
                evals = budget - rem;
                (c0, sd, md, so)
            } else {
                let mut c0 = self.alloc_buf();
                self.eval_into(&q_buf[..dof], &mut c0, phase)?;
                let sd = self.init_min_depths(&c0);
                let so = Self::any_outside(sd.as_slice());
                (c0, sd.clone(), sd, so)
            };
        let (mut c_next, mut c_mid) = (self.alloc_buf(), self.alloc_buf());
        let mut pending = [(0.0f64, 0.0f64); MAX_DEPTH];
        let mut t_prev = 0.0f64;
        for k in 1..=KNOTS {
            let t_knot = traj.duration * k as f64 / KNOTS as f64;
            let (mut sp, mut cur_t0, mut cur_t1) = (0usize, t_prev, t_knot);
            traj.sample_positions_into(cur_t1, &mut q_buf[..dof]);
            self.eval_into(&q_buf[..dof], &mut c_next, phase)?;
            self.check_readonly_with_start_outside(&c_next, &min_depths, phase, start_outside)?;
            loop {
                traj.travel_bound_into(cur_t0, cur_t1, &mut tr_buf[..arm_dof]);
                let Some(SplitWitness { slot, depth: d_max, min_depth: min_d, .. }) = self.interval_needs_split(&c_prev, &c_next, &min_depths, &tr_buf[..arm_dof], arm_dof, None, false)? else {
                    self.check_and_advance_with_start_outside(&c_next, &mut min_depths, phase, start_outside)?;
                    std::mem::swap(&mut c_prev, &mut c_next);
                    if sp == 0 { break; }
                    sp -= 1;
                    let (nt0, nt1) = pending[sp];
                    cur_t0 = nt0;
                    cur_t1 = nt1;
                    traj.sample_positions_into(cur_t1, &mut q_buf[..dof]);
                    self.eval_into(&q_buf[..dof], &mut c_next, phase)?;
                    self.check_readonly_with_start_outside(&c_next, &min_depths, phase, start_outside)?;
                    continue;
                };
                if cur_t1 - cur_t0 <= 1e-9 { return Err(self.describe_failure_inner(slot, -d_max, d_max, min_d, phase, start_outside, true)); }
                if evals >= budget || sp >= MAX_DEPTH { return Err(self.budget_failure(budget, phase, Some(slot), start_outside)); }
                evals += 1;
                let tm = 0.5 * (cur_t0 + cur_t1);
                traj.sample_positions_into(tm, &mut q_buf[..dof]);
                self.eval_into(&q_buf[..dof], &mut c_mid, phase)?;
                self.check_readonly_with_start_outside(&c_mid, &min_depths, phase, start_outside)?;
                pending[sp] = (tm, cur_t1);
                sp += 1;
                cur_t1 = tm;
                std::mem::swap(&mut c_next, &mut c_mid);
            }
            t_prev = t_knot;
        }
        self.check_terminal_progress(start_depths.as_slice(), c_prev.as_slice(), phase)
    }

}

#[cfg(test)]
mod split_witness_tests {
    use super::*;
    use crate::model::{ArmConfig, KeepoutBox, LinkCapsule};

    #[test]
    fn later_point_or_capsule_keepout_can_extend_the_current_interval_budget() {
        let mut config = ArmConfig::rebot_dm();
        let ws = config.workspace.as_mut().unwrap();
        ws.check_points_end_m.clear();
        ws.link_capsules = vec![LinkCapsule {
            id: "tip_capsule".into(),
            frame: "end_link".into(),
            a_m: [0.0; 3],
            b_m: [0.01, 0.0, 0.0],
            radius_m: 0.01,
        }];
        ws.self_collision_enabled = false;
        ws.keepout_boxes = vec![KeepoutBox {
            name: "probe".into(),
            min_m: [1.0; 3],
            max_m: [2.0; 3],
        }];
        config.camera_mount.offset_m = None;
        let eval = WorkspaceEvaluator::new(&config.arm_model, ws, &config.camera_mount);
        assert_eq!(eval.num_geoms, 2);
        assert_eq!(eval.slots_per_geom, 8);
        let mut clr = vec![1.0; eval.total_slots];
        let min_depths = vec![0.0; eval.total_slots];
        let mut bounds = [0.0; 2];
        let tr = [0.1, 0.0, 0.0, 0.0, 0.0, 0.0];
        let mut classify = |clr: &[f64], seek| {
            eval.interval_needs_split_slice_rt(
                clr, clr, &min_depths, &tr, 6, &mut bounds, "test", None, seek,
            ).unwrap().unwrap()
        };

        clr[0] = 0.0; // An earlier floor slot requires a split.
        let floor_only = classify(&clr, true);
        assert_eq!(floor_only.slot, 0);
        assert!(!floor_only.keepout_unresolved);
        for keepout_slot in [7, 15] {
            clr[keepout_slot] = 0.0;
            let ordinary_scan = classify(&clr, false);
            assert_eq!(ordinary_scan.slot, 0);
            assert!(!ordinary_scan.keepout_unresolved);
            let extended_scan = classify(&clr, true);
            assert_eq!(extended_scan.slot, 0, "retain the original failure witness");
            assert!(extended_scan.keepout_unresolved);
            clr[keepout_slot] = 1.0;
        }
    }
}
