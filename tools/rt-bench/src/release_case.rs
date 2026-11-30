use super::{faithful, pace_next, summarize, Cli, Fixture, ReleasePriority, StatsUs};
use armd::chain::RtWorkspaceCaps;
use serde::Serialize;
use std::time::{Duration, Instant};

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
    #[serde(flatten)]
    stats: StatsUs,
    pre_commit: StatsUs,
    commit_to_target: StatsUs,
    target_to_output: StatsUs,
    output_through_release_end: StatsUs,
    // All bisections occur in the output window. Pre-output time bounds non-sweep
    // work from below, while full-release time bounds it from above.
    non_sweep_lower_bound: StatsUs,
    #[serde(skip_serializing_if = "Option::is_none")]
    wake_late: Option<StatsUs>,
}

pub(super) fn run(cli: &Cli, fx: &Fixture, caps: RtWorkspaceCaps, case: &str) -> bool {
    let check = |release: &faithful::Prepared, sample: &faithful::Sample| {
        assert!(
            release.installed(sample),
            "{} install: {:?}",
            fx.name,
            sample.report
        );
        assert_eq!(
            sample.cells, caps.bridge_cells,
            "{} install bridge cells",
            fx.name
        );
        assert_eq!(
            sample.raw_cells, caps.bridge_cells,
            "{} raw bridge cells",
            fx.name
        );
        assert_eq!(
            sample.sweeps,
            caps.parity_sweep_fks + caps.fallback_sweep_fks,
            "{} combined tracking and braking bisections",
            fx.name
        );
        assert!(
            sample.primary_refused_budget && sample.braking_refused_budget && sample.stop,
            "{} fail-closed tracking",
            fx.name
        );
    };
    for _ in 0..cli.warmup {
        let mut release = faithful::Prepared::new(fx);
        let sample = release.sample();
        check(&release, &sample);
    }
    let mut total = Vec::with_capacity(cli.iters);
    let mut phases: [Vec<f64>; 4] = std::array::from_fn(|_| Vec::with_capacity(cli.iters));
    let mut pre_output = Vec::with_capacity(cli.iters);
    let mut wake = Vec::with_capacity(cli.iters);
    let (mut allocs, mut frees) = (0, 0);
    let period = Duration::from_millis(cli.period_ms);
    const BATCH: usize = 16;
    for first in (0..cli.iters).step_by(BATCH) {
        let mut releases: Vec<_> = (0..(cli.iters - first).min(BATCH))
            .map(|_| faithful::Prepared::new(fx))
            .collect();
        let _priority = cli.rt_fifo.then(|| ReleasePriority::raise(cli.rt_prio));
        let mut next_release = Instant::now() + period;
        for release in &mut releases {
            if !period.is_zero() {
                wake.push(pace_next(&mut next_release, period));
            }
            let sample = release.sample();
            check(release, &sample);
            allocs += sample.allocs;
            frees += sample.frees;
            total.push(sample.elapsed_us);
            pre_output.push(sample.elapsed_us - sample.phase_us[2]);
            phases[0].push((sample.elapsed_us - sample.phase_us.iter().sum::<f64>()).max(0.0));
            for (values, elapsed) in phases[1..].iter_mut().zip(sample.phase_us) {
                values.push(elapsed);
            }
        }
    }
    let [pre_commit, commit_to_target, target_to_output, output_through_release_end] =
        phases.each_mut().map(|samples| summarize(samples));
    let record = Record {
        kind: "production_release",
        fixture: fx.name,
        case,
        slots: caps.total_slots,
        dof: caps.arm_dof,
        iters: cli.iters,
        period_ms: cli.period_ms,
        allocs,
        frees,
        cert_cells_cap: caps.bridge_cells,
        cert_cells_used: caps.bridge_cells,
        sweep_fks_cap: caps.parity_sweep_fks,
        sweep_fks_used: caps.parity_sweep_fks,
        fallback_reserve_fks: caps.fallback_sweep_fks,
        stats: summarize(&mut total),
        pre_commit,
        commit_to_target,
        target_to_output,
        output_through_release_end,
        non_sweep_lower_bound: summarize(&mut pre_output),
        wake_late: (!wake.is_empty()).then(|| summarize(&mut wake)),
    };
    println!(
        "{}",
        serde_json::to_string(&record).expect("json serialize")
    );
    allocs == 0 && frees == 0
}
