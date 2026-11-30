use super::{counted, pace_next, summarize, Cli, Fixture, ReleasePriority, StatsUs};
use armd::chain::{
    EvalBufs, RtCertBudget, RtReleaseWsBudget, RtWorkspaceCaps, WorkspaceEvaluator,
    WorkspaceFailureKindRt,
};
use armd::SupervisorInner;
use serde::Serialize;
use std::time::{Duration, Instant};

#[derive(Default)]
pub(super) struct Overrides {
    pub shared: Option<usize>,
    pub reserve: Option<usize>,
}

impl Overrides {
    pub(super) fn enabled(&self) -> bool {
        self.shared.is_some() || self.reserve.is_some()
    }

    fn apply(&self, mut caps: RtWorkspaceCaps) -> Result<RtWorkspaceCaps, &'static str> {
        let shared = self.shared.unwrap_or(caps.parity_sweep_fks);
        let reserve = self.reserve.unwrap_or(caps.fallback_sweep_fks);
        if shared == 0 || shared > caps.parity_sweep_fks {
            return Err("shared sweep cap must be within the shipped allowance");
        }
        if reserve == 0 || reserve > shared || reserve > caps.fallback_sweep_fks {
            return Err("braking reserve must fit both the shared cap and the shipped reserve");
        }
        caps.parity_sweep_fks = shared;
        caps.lead_sweep_fks = shared;
        caps.fallback_sweep_fks = reserve;
        Ok(caps)
    }
}

struct Grazing<'a> {
    start: &'a [f32],
    target: &'a [f32],
    clearance: &'a [f64],
    depths: &'a [f64],
}

impl Grazing<'_> {
    fn exhaust(
        &self,
        model: &Fixture,
        caps: RtWorkspaceCaps,
        bufs: &mut EvalBufs,
        min_depths: &mut [f64],
    ) -> [f64; 2] {
        let budget = RtReleaseWsBudget::for_caps(caps);
        let cap = usize::from(budget.parity_sweep_fks);
        let mut times = [0.0; 2];
        for (available, elapsed) in [budget.shared_sweep_rem, budget.fallback_reserve_rem]
            .into_iter()
            .zip(&mut times)
        {
            let started = Instant::now();
            let eval = WorkspaceEvaluator::new_with_tcp_in(
                &model.model,
                &model.ws,
                &model.cam,
                [0.0; 3],
                bufs,
            );
            min_depths.copy_from_slice(self.depths);
            let mut remaining = usize::from(available);
            let before = EvalBufs::rt_fk_eval_count();
            let result = SupervisorInner::test_rt_step_cert_or_sweep(
                &eval,
                self.start,
                self.target,
                self.clearance,
                min_depths,
                &mut remaining,
                cap,
                &mut RtCertBudget::new(0),
                "cap_trial",
                bufs,
            );
            eval.recycle(bufs);
            *elapsed = started.elapsed().as_secs_f64() * 1e6;
            assert!(
                matches!(
                    result,
                    Err(e) if matches!(e.kind, WorkspaceFailureKindRt::BudgetExceeded {
                        max_budget, ..
                    } if max_budget == cap)
                ),
                "{}: grazing trial must refuse on budget exhaustion: {result:?}",
                model.name
            );
            assert_eq!(remaining, 0);
            assert_eq!(
                EvalBufs::rt_fk_eval_count() - before,
                1 + usize::from(available)
            );
            assert_eq!(
                min_depths, self.depths,
                "refusal must preserve caller depths"
            );
        }
        times
    }
}

#[derive(Serialize)]
struct Record<'a> {
    kind: &'static str,
    fixture: &'a str,
    case: &'a str,
    slots: usize,
    dof: usize,
    iters: usize,
    period_ms: u64,
    allocs: usize,
    frees: usize,
    cert_cells_cap: usize,
    cert_cells_used: usize,
    sweep_fks_cap: usize,
    sweep_fks_used: usize,
    fallback_reserve_fks: usize,
    shared_sweep: StatsUs,
    braking_sweep: StatsUs,
    #[serde(flatten)]
    stats: StatsUs,
}

pub(super) fn run(
    cli: &Cli,
    fx: &Fixture,
    caps: RtWorkspaceCaps,
    (clearance, depths): (&[f64], &[f64]),
    case: String,
) -> bool {
    let caps = cli
        .trial
        .apply(caps)
        .unwrap_or_else(|why| panic!("{}: {why}", fx.name));
    let graze = Grazing {
        start: &fx.q_in_a,
        target: &fx.q_in_b,
        clearance,
        depths,
    };
    let mut bufs = EvalBufs::default();
    bufs.prepare_for(&fx.model, &fx.ws, &fx.cam, [0.0; 3]);
    let mut min_depths = depths.to_vec();
    for _ in 0..cli.warmup.max(1) {
        graze.exhaust(fx, caps, &mut bufs, &mut min_depths);
    }

    let mut sweep = Vec::with_capacity(cli.iters);
    let mut brake = Vec::with_capacity(cli.iters);
    let mut total = Vec::with_capacity(cli.iters);
    let period = Duration::from_millis(cli.period_ms);
    let (mut allocs, mut frees) = (0, 0);
    {
        let _priority = cli.rt_fifo.then(|| ReleasePriority::raise(cli.rt_prio));
        let mut next_release = Instant::now() + period;
        for _ in 0..cli.iters {
            if !period.is_zero() {
                pace_next(&mut next_release, period);
            }
            let started = Instant::now();
            let ([s, b], a, f) = counted(|| graze.exhaust(fx, caps, &mut bufs, &mut min_depths));
            total.push(started.elapsed().as_secs_f64() * 1e6);
            sweep.push(s);
            brake.push(b);
            allocs += a;
            frees += f;
        }
    }
    let record = Record {
        kind: "sweep_cap_trial",
        case: &case,
        fixture: fx.name,
        slots: caps.total_slots,
        dof: caps.arm_dof,
        iters: cli.iters,
        period_ms: cli.period_ms,
        allocs,
        frees,
        cert_cells_cap: 0,
        cert_cells_used: 0,
        sweep_fks_cap: caps.parity_sweep_fks,
        sweep_fks_used: caps.parity_sweep_fks,
        fallback_reserve_fks: caps.fallback_sweep_fks,
        shared_sweep: summarize(&mut sweep),
        braking_sweep: summarize(&mut brake),
        stats: summarize(&mut total),
    };
    println!(
        "{}",
        serde_json::to_string(&record).expect("json serialize")
    );
    allocs == 0 && frees == 0
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn caps_preserve_shipped_defaults_and_reject_expansion() {
        for (slots, reserve) in [(119, 7), (135, 6), (183, 6)] {
            let caps = RtWorkspaceCaps::derive(slots, 6);
            assert_eq!(Overrides::default().apply(caps), Ok(caps));
            assert_eq!(caps.parity_sweep_fks, 16);
            let trial = Overrides {
                shared: Some(12),
                reserve: None,
            }
            .apply(caps)
            .unwrap();
            assert_eq!(
                (
                    trial.parity_sweep_fks,
                    trial.lead_sweep_fks,
                    trial.fallback_sweep_fks
                ),
                (12, 12, reserve)
            );
            assert!(Overrides {
                shared: Some(17),
                reserve: None
            }
            .apply(caps)
            .is_err());
            assert!(Overrides {
                shared: Some(16),
                reserve: Some(reserve + 1)
            }
            .apply(caps)
            .is_err());
        }
    }

    #[test]
    fn lower_caps_exhaust_without_advancing_depths() {
        let fx = super::super::build_shipped_fixture("trial", 1, 135);
        let caps = Overrides {
            shared: Some(16),
            reserve: Some(6),
        }
        .apply(RtWorkspaceCaps::derive(135, 6))
        .unwrap();
        let mut bufs = EvalBufs::default();
        bufs.prepare_for(&fx.model, &fx.ws, &fx.cam, [0.0; 3]);
        let eval =
            WorkspaceEvaluator::new_with_tcp_in(&fx.model, &fx.ws, &fx.cam, [0.0; 3], &mut bufs);
        let mut clearance = eval.alloc_buf();
        eval.eval_into(&fx.q_in_a, &mut clearance, "test").unwrap();
        let depths = eval.init_min_depths(&clearance);
        eval.recycle(&mut bufs);
        let graze = Grazing {
            start: &fx.q_in_a,
            target: &fx.q_in_b,
            clearance: clearance.as_slice(),
            depths: depths.as_slice(),
        };
        graze.exhaust(&fx, caps, &mut bufs, &mut depths.as_slice().to_vec());
    }
}
