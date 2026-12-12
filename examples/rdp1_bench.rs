//! Offline synthetic workload. Run with `cargo run --release --example rdp1_bench`.
//! Add `-- --rate-hz 50 --seconds 10` to pace the combined workload.
//! JSON lines go to stdout, the human-readable summary to stderr. Times measure
//! computation only, excluding pacing sleeps and IK result classification.

use std::hint::black_box;
use std::path::PathBuf;
use std::time::{Duration, Instant};

use armd::kinematics::{self, Pose};
use armd::model::ArmConfig;
use armd::motion::{IK_LIMIT_MARGIN, MAX_SAMPLE_JUMP_RAD};
use armd::policy_runtime::{
    compute_residual_release_digest, encode_rmlp_bytes, prepare_policy_from_snapshot, Activation,
    MlpLayerSpec, PolicySnapshot, PreparedPolicy, ResidualModelSnapshot, StrictPolicyContract,
};
use serde_json::json;

const DEFAULT_STEPS: usize = 1000;
const MIN_RATE_HZ: f64 = 1.0;
const MAX_RATE_HZ: f64 = 1000.0;
const MIN_SECONDS: f64 = 0.01;
const MAX_SECONDS: f64 = 600.0;
const MAX_PACED_STEPS: usize = 600_000;
const SEED_Q: u64 = 0x5244_5031_515f_3031;
const SEED_DELTA: u64 = 0x5244_5031_4445_4c54;
const SEED_RMLP: u64 = 0x5244_5031_524d_4c50;

#[derive(Clone, Copy, Debug)]
struct Rng(u64);

impl Rng {
    fn new(seed: u64) -> Self {
        Self(seed)
    }

    fn next_u64(&mut self) -> u64 {
        let mut x = self.0;
        x ^= x << 13;
        x ^= x >> 7;
        x ^= x << 17;
        self.0 = x;
        x
    }

    fn uniform_f64(&mut self, lo: f64, hi: f64) -> f64 {
        let u = (self.next_u64() >> 11) as f64 / ((1u64 << 53) as f64);
        lo + u * (hi - lo)
    }

    fn uniform_f32(&mut self, lo: f32, hi: f32) -> f32 {
        self.uniform_f64(f64::from(lo), f64::from(hi)) as f32
    }
}

#[derive(Clone, Copy, Debug, Default)]
struct VmStatus {
    vm_hwm_kb: Option<u64>,
    vm_rss_kb: Option<u64>,
}

fn read_vm_status() -> VmStatus {
    let Ok(text) = std::fs::read_to_string("/proc/self/status") else {
        return VmStatus::default();
    };
    let mut out = VmStatus::default();
    for line in text.lines() {
        if let Some(rest) = line.strip_prefix("VmHWM:") {
            out.vm_hwm_kb = rest.split_whitespace().next().and_then(|s| s.parse().ok());
        } else if let Some(rest) = line.strip_prefix("VmRSS:") {
            out.vm_rss_kb = rest.split_whitespace().next().and_then(|s| s.parse().ok());
        }
    }
    out
}

#[derive(Clone, Copy, Debug, Default)]
struct IkFailures {
    ok: usize,
    unreachable: usize,
    branch_flip: usize,
    other: usize,
}

#[derive(Clone, Debug)]
struct StatsRow {
    name: String,
    n: usize,
    median_us: f64,
    p90_us: f64,
    p99_us: f64,
    max_us: f64,
    vm_before: VmStatus,
    vm_after: VmStatus,
    ik_failures: Option<IkFailures>,
}

fn percentile_us(sorted: &[u64], pct: f64) -> f64 {
    if sorted.is_empty() {
        return 0.0;
    }
    let idx = ((sorted.len() - 1) as f64 * pct).round() as usize;
    sorted[idx.min(sorted.len() - 1)] as f64 / 1000.0
}

fn summarize_ns(
    name: &str,
    mut samples_ns: Vec<u64>,
    vm_before: VmStatus,
    vm_after: VmStatus,
    ik_failures: Option<IkFailures>,
) -> StatsRow {
    samples_ns.sort_unstable();
    let n = samples_ns.len();
    let max_us = samples_ns.last().copied().unwrap_or(0) as f64 / 1000.0;
    StatsRow {
        name: name.to_string(),
        n,
        median_us: percentile_us(&samples_ns, 0.50),
        p90_us: percentile_us(&samples_ns, 0.90),
        p99_us: percentile_us(&samples_ns, 0.99),
        max_us,
        vm_before,
        vm_after,
        ik_failures,
    }
}

fn emit_json_line(row: &StatsRow) {
    let mut obj = json!({
        "measurement": row.name,
        "n": row.n,
        "median_us": (row.median_us * 100.0).round() / 100.0,
        "p90_us": (row.p90_us * 100.0).round() / 100.0,
        "p99_us": (row.p99_us * 100.0).round() / 100.0,
        "max_us": (row.max_us * 100.0).round() / 100.0,
        "vm_hwm_before_kb": row.vm_before.vm_hwm_kb,
        "vm_rss_before_kb": row.vm_before.vm_rss_kb,
        "vm_hwm_after_kb": row.vm_after.vm_hwm_kb,
        "vm_rss_after_kb": row.vm_after.vm_rss_kb,
    });
    if let Some(f) = row.ik_failures {
        obj["ik_ok"] = json!(f.ok);
        obj["ik_unreachable"] = json!(f.unreachable);
        obj["ik_branch_flip"] = json!(f.branch_flip);
        obj["ik_other"] = json!(f.other);
    }
    println!("{obj}");
}

fn print_human_table(rows: &[StatsRow]) {
    eprintln!();
    eprintln!(
        "{:<18} {:>6} {:>9} {:>9} {:>9} {:>9}  {:>15}  {:>15}",
        "measurement", "n", "med(us)", "p90(us)", "p99(us)", "max(us)", "VmHWM(kB b->a)", "VmRSS(kB b->a)"
    );
    eprintln!("{}", "-".repeat(102));
    for r in rows {
        let fmt_vm = |b: Option<u64>, a: Option<u64>| match (b, a) {
            (Some(x), Some(y)) => format!("{x}->{y}"),
            _ => "n/a".to_string(),
        };
        eprintln!(
            "{:<18} {:>6} {:>9.2} {:>9.2} {:>9.2} {:>9.2}  {:>15}  {:>15}",
            r.name,
            r.n,
            r.median_us,
            r.p90_us,
            r.p99_us,
            r.max_us,
            fmt_vm(r.vm_before.vm_hwm_kb, r.vm_after.vm_hwm_kb),
            fmt_vm(r.vm_before.vm_rss_kb, r.vm_after.vm_rss_kb),
        );
        if let Some(f) = r.ik_failures {
            eprintln!(
                "  ik outcomes: ok={} unreachable={} branch_flip={} other={}",
                f.ok, f.unreachable, f.branch_flip, f.other
            );
        }
    }
}

fn load_so_arm101_config() -> Result<ArmConfig, String> {
    let path = concat!(env!("CARGO_MANIFEST_DIR"), "/profiles/so_arm101.json");
    let mut cfg = ArmConfig::from_profile_file(path)?;
    cfg.validate()?;
    Ok(cfg)
}

fn build_random_rmlp(dims: &[usize], rng: &mut Rng) -> Result<(Vec<u8>, usize), String> {
    let mut layers = Vec::with_capacity(dims.len() - 1);
    let mut total_params = 0usize;
    for (idx, win) in dims.windows(2).enumerate() {
        let (in_dim, out_dim) = (win[0], win[1]);
        let act = if idx + 1 == dims.len() - 1 {
            Activation::None
        } else {
            Activation::Relu
        };
        let scale = (1.0f32 / (in_dim as f32).sqrt()).min(0.1);
        let weights: Vec<f32> = (0..in_dim * out_dim)
            .map(|_| rng.uniform_f32(-scale, scale))
            .collect();
        let bias: Vec<f32> = (0..out_dim).map(|_| rng.uniform_f32(-0.02, 0.02)).collect();
        total_params += weights.len() + bias.len();
        layers.push(MlpLayerSpec::new(in_dim, out_dim, act, weights, bias));
    }
    let bytes = encode_rmlp_bytes(&layers).map_err(|e| format!("encode_rmlp_bytes: {e}"))?;
    Ok((bytes, total_params))
}

fn build_residual_policy(cfg: &ArmConfig, rng: &mut Rng) -> Result<(PreparedPolicy, usize, usize), String> {
    let (base_bytes, base_params) = build_random_rmlp(&[6, 258, 258, 6], rng)?;
    let (res_bytes, res_params) = build_random_rmlp(&[12, 164, 164, 6], rng)?;
    let manifest = json!({
        "format": "rebot-onnx-policy/v1",
        "name": "rdp1_bench_residual",
        "robot": "so-arm101",
        "unit_mode": "rad",
        "action_dim": 6,
        "action_space": "joint_positions",
        "joint_names": cfg.joint_names,
        "model_file": "base.rmlp",
        "residual": {
            "model_file": "residual.rmlp",
            "scale": 1.0,
            "max_residual": 0.5,
            "input_includes_base_action": true
        }
    });
    let pj_bytes = serde_json::to_vec(&manifest).map_err(|e| format!("manifest json: {e}"))?;
    let digest =
        compute_residual_release_digest(&pj_bytes, &base_bytes, "base.rmlp", &res_bytes, "residual.rmlp");
    let snapshot = PolicySnapshot {
        dir_path: PathBuf::from("."),
        policy_json_bytes: pj_bytes,
        model_rel_posix: "base.rmlp".into(),
        model_bytes: base_bytes,
        residual_model: Some(ResidualModelSnapshot {
            model_rel_posix: "residual.rmlp".into(),
            model_bytes: res_bytes,
        }),
        release_digest: digest,
    };
    let contract = StrictPolicyContract::parse(&snapshot.policy_json_bytes)
        .map_err(|e| format!("parse contract: {e}"))?;
    let prepared = prepare_policy_from_snapshot(snapshot, contract, cfg)
        .map_err(|e| format!("prepare_policy_from_snapshot: {e}"))?;
    Ok((prepared, base_params, res_params))
}

fn generate_test_cases(cfg: &ArmConfig, n: usize) -> Vec<([f64; 6], [f32; 6], Pose)> {
    let arm_dof = cfg.arm_model.arm_dof();
    let mut rng_q = Rng::new(SEED_Q);
    let mut rng_d = Rng::new(SEED_DELTA);
    let mut cases = Vec::with_capacity(n);
    for _ in 0..n {
        let mut q = [0.0f64; 6];
        for i in 0..arm_dof {
            let lo = f64::from(cfg.limits[i].min_position) + 0.1;
            let hi = f64::from(cfg.limits[i].max_position) - 0.1;
            q[i] = rng_q.uniform_f64(lo, hi);
        }
        let q32: [f32; 6] = std::array::from_fn(|i| q[i] as f32);
        let fk = cfg.arm_model.fk(&q);
        let dp = [
            rng_d.uniform_f64(-0.015, 0.015),
            rng_d.uniform_f64(-0.015, 0.015),
            rng_d.uniform_f64(-0.015, 0.015),
        ];
        let droll = rng_d.uniform_f64(-0.15, 0.15);
        let dpitch = rng_d.uniform_f64(-0.15, 0.15);
        let dr = kinematics::exp_r(&[droll, dpitch, 0.0]);
        let target = Pose::new(
            kinematics::mat_mul(&fk.r, &dr),
            [fk.p[0] + dp[0], fk.p[1] + dp[1], fk.p[2] + dp[2]],
        );
        cases.push((q, q32, target));
    }
    cases
}

fn ik_bounds(cfg: &ArmConfig) -> ([f64; 6], [f64; 6]) {
    let arm_dof = cfg.arm_model.arm_dof();
    let mut lo = [0.0f64; 6];
    let mut hi = [0.0f64; 6];
    for i in 0..arm_dof {
        lo[i] = f64::from(cfg.limits[i].min_position) + IK_LIMIT_MARGIN;
        hi[i] = f64::from(cfg.limits[i].max_position) - IK_LIMIT_MARGIN;
    }
    (lo, hi)
}

fn classify_ik(cfg: &ArmConfig, q_seed: &[f64; 6], sol: &kinematics::IkResult, failures: &mut IkFailures) {
    let arm_dof = cfg.arm_model.arm_dof();
    if !sol.ok {
        failures.unreachable += 1;
        return;
    }
    let within_limits = (0..arm_dof).all(|i| {
        let l = &cfg.limits[i];
        sol.q[i].is_finite() && sol.q[i] >= f64::from(l.min_position) && sol.q[i] <= f64::from(l.max_position)
    });
    if !within_limits {
        failures.other += 1;
        return;
    }
    let max_dq = (0..arm_dof)
        .map(|i| (sol.q[i] - q_seed[i]).abs())
        .fold(0.0f64, f64::max);
    if max_dq > MAX_SAMPLE_JUMP_RAD {
        failures.branch_flip += 1;
    } else {
        failures.ok += 1;
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
enum Workload {
    Fk,
    Ik,
    Residual,
    Combined,
    Paced { steps: usize, period: Duration },
}

fn measure(
    workload: Workload,
    cfg: &ArmConfig,
    policy: &mut PreparedPolicy,
    cases: &[([f64; 6], [f32; 6], Pose)],
) -> Result<StatsRow, String> {
    use Workload::*;
    let (name, steps, period) = match workload {
        Fk => ("fk", cases.len(), None),
        Ik => ("local_ik", cases.len(), None),
        Residual => ("residual_rmlp", cases.len(), None),
        Combined => ("phase_b_combined", cases.len(), None),
        Paced { steps, period } => ("phase_b_paced", steps, Some(period)),
    };
    let (lo, hi) = ik_bounds(cfg);
    let vm_before = read_vm_status();
    let mut samples = Vec::with_capacity(steps);
    let mut outcomes = None;
    let mut next_tick = Instant::now();
    for (q, q32, target) in cases.iter().cycle().take(steps) {
        let start = Instant::now();
        if workload == Fk {
            black_box(cfg.arm_model.fk(black_box(q)));
        }
        let sol = matches!(workload, Ik | Combined | Paced { .. }).then(|| {
            cfg.arm_model
                .solve_dls_ex(black_box(target), black_box(q), &lo, &hi, kinematics::PAR.w, true)
        });
        if matches!(workload, Residual | Combined | Paced { .. }) {
            black_box(
                policy
                    .step_infer(black_box(q32))
                    .map_err(|e| format!("step_infer: {e}"))?,
            );
        }
        black_box(&sol);
        samples.push(start.elapsed().as_nanos() as u64);
        if let Some(sol) = sol {
            classify_ik(cfg, q, &sol, outcomes.get_or_insert_with(IkFailures::default));
        }
        if let Some(period) = period {
            next_tick += period;
            if let Some(rem) = next_tick.checked_duration_since(Instant::now()) {
                std::thread::sleep(rem);
            }
        }
    }
    Ok(summarize_ns(name, samples, vm_before, read_vm_status(), outcomes))
}

fn parse_args(args: &[String]) -> Result<Vec<Workload>, String> {
    use Workload::*;
    if args.is_empty() {
        return Ok(vec![Fk, Ik, Residual, Combined]);
    }
    let (mut rate, mut seconds) = (None, None);
    for pair in args.chunks(2) {
        let slot = match pair[0].as_str() {
            "--rate-hz" => &mut rate,
            "--seconds" => &mut seconds,
            arg => return Err(format!("unknown argument: {arg}")),
        };
        let arg = &pair[0];
        if slot.is_some() {
            return Err(format!("duplicate argument: {arg}"));
        }
        let raw = pair.get(1).ok_or_else(|| format!("{arg} requires a value"))?;
        *slot = Some(raw.parse::<f64>().map_err(|_| format!("invalid {arg}: {raw}"))?);
    }
    let (Some(rate), Some(seconds)) = (rate, seconds) else {
        return Err("provide both --rate-hz and --seconds".into());
    };
    if !(MIN_RATE_HZ..=MAX_RATE_HZ).contains(&rate)
        || !(MIN_SECONDS..=MAX_SECONDS).contains(&seconds)
        || (rate * seconds).ceil() > MAX_PACED_STEPS as f64
    {
        return Err(format!("expected --rate-hz {MIN_RATE_HZ}..={MAX_RATE_HZ}, --seconds {MIN_SECONDS}..={MAX_SECONDS} and at most {MAX_PACED_STEPS} samples"));
    }
    Ok(vec![Paced {
        steps: ((rate * seconds).round() as usize).max(1),
        period: Duration::from_secs_f64(1.0 / rate),
    }])
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let args: Vec<_> = std::env::args_os()
        .skip(1)
        .map(|arg| arg.into_string().map_err(|_| "arguments must be valid UTF-8"))
        .collect::<Result<_, _>>()?;
    if args.len() == 1 && matches!(args[0].as_str(), "--help" | "-h") {
        println!("Usage: rdp1_bench [--rate-hz N --seconds S]");
        println!("Duration is rounded to the nearest whole period, with a minimum of one period.");
        return Ok(());
    }
    let workloads = parse_args(&args)?;
    let cfg = load_so_arm101_config()?;
    let mut rng_rmlp = Rng::new(SEED_RMLP);
    let (mut prepared, base_params, res_params) = build_residual_policy(&cfg, &mut rng_rmlp)?;
    let cases = generate_test_cases(&cfg, DEFAULT_STEPS);

    eprintln!(
        "# rdp1_bench: profile={:?} arm_dof={} base_params={} res_params={}",
        cfg.profile_id,
        cfg.arm_model.arm_dof(),
        base_params,
        res_params
    );

    let rows: Vec<_> = workloads
        .into_iter()
        .map(|workload| measure(workload, &cfg, &mut prepared, &cases))
        .collect::<Result<_, _>>()?;
    for row in &rows {
        emit_json_line(row);
    }
    print_human_table(&rows);
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn paced_limits_are_checked_before_allocation() {
        let parse = |s: &str| parse_args(&s.split_whitespace().map(str::to_owned).collect::<Vec<_>>());
        assert_eq!(
            parse("--rate-hz 1 --seconds 0.01").unwrap(),
            [Workload::Paced {
                steps: 1,
                period: Duration::from_secs(1)
            }]
        );
        assert_eq!(
            parse("--seconds 600 --rate-hz 1000").unwrap(),
            [Workload::Paced {
                steps: 600_000,
                period: Duration::from_millis(1)
            }]
        );
        for bad in [
            "--rate-hz 0.99 --seconds 1",
            "--rate-hz 1000.1 --seconds 1",
            "--rate-hz 10 --seconds 0.009",
            "--rate-hz 10 --seconds 600.1",
            "--rate-hz NaN --seconds 1",
            "--rate-hz 1 --seconds inf",
            "--rate-hz 1",
            "--seconds",
            "--rate-hz 1 --seconds 1 --seconds 2",
            "--rate-hz 1e-300 --seconds 10",
            "--bad 1",
        ] {
            assert!(parse(bad).is_err(), "{bad}");
        }
    }

    #[test]
    fn sorted_percentiles_are_microseconds() {
        let vm = VmStatus::default();
        let row = summarize_ns("test", (0..=100).rev().map(|i| i * 1000).collect(), vm, vm, None);
        assert_eq!(row.n, 101);
        assert_eq!(
            [row.median_us, row.p90_us, row.p99_us, row.max_us],
            [50.0, 90.0, 99.0, 100.0]
        );
    }

    #[test]
    fn every_ik_result_gets_one_class() {
        let cfg = load_so_arm101_config().unwrap();
        let mut counts = IkFailures::default();
        let mut sol = kinematics::IkResult {
            ok: true,
            q: [0.0; 6],
            ep: 0.0,
            er: 0.0,
            iterations: 0,
        };
        for (ok, pos) in [(true, 0.0), (true, 0.2), (true, f64::NAN), (false, 0.0)] {
            sol.ok = ok;
            sol.q[0] = pos;
            classify_ik(&cfg, &[0.0; 6], &sol, &mut counts);
        }
        assert_eq!(
            [counts.ok, counts.branch_flip, counts.other, counts.unreachable],
            [1; 4]
        );
    }
}
