//! `JogState::step` / `commit` / `reseed` make no heap allocation (wasm-jog-spec A1), on the
//! built-in B601-DM model and the SO-ARM101 URDF chain, across OK, singular, limited, refused,
//! branch and invalid-input steps.

use std::alloc::{GlobalAlloc, Layout, System};
use std::sync::atomic::Ordering;

use armd::jog::snapshot::{served_period_s, JogModel, KinSnapshot};
use armd::jog::{JogInput, JogState};
use armd::model::ArmConfig;

struct Counting;
// per thread: only the measured thread's allocations count (the test harness and any other
// thread of the process may allocate meanwhile)
thread_local! {
    static COUNTING_HERE: std::cell::Cell<bool> = const { std::cell::Cell::new(false) };
    // per thread, so a concurrent test cannot reset or add to this test's count
    static ALLOCS_HERE: std::cell::Cell<usize> = const { std::cell::Cell::new(0) };
}
struct AllocCount;
impl AllocCount {
    fn store(&self, v: usize, _o: Ordering) { ALLOCS_HERE.with(|c| c.set(v)); }
    fn load(&self, _o: Ordering) -> usize { ALLOCS_HERE.with(|c| c.get()) }
}
static ALLOCS: AllocCount = AllocCount;
fn add_alloc() { let _ = ALLOCS_HERE.try_with(|c| c.set(c.get() + 1)); }

struct CountingFlag;
impl CountingFlag {
    fn store(&self, on: bool, _o: Ordering) { COUNTING_HERE.with(|c| c.set(on)); }
}
static COUNTING: CountingFlag = CountingFlag;

fn counting() -> bool { COUNTING_HERE.try_with(|c| c.get()).unwrap_or(false) }

// SAFETY: delegates to System with the original arguments; the counters never allocate.
unsafe impl GlobalAlloc for Counting {
    unsafe fn alloc(&self, l: Layout) -> *mut u8 {
        if counting() { add_alloc(); }
        unsafe { System.alloc(l) }
    }
    unsafe fn dealloc(&self, p: *mut u8, l: Layout) {
        if counting() { add_alloc(); }
        unsafe { System.dealloc(p, l) }
    }
    unsafe fn realloc(&self, p: *mut u8, l: Layout, n: usize) -> *mut u8 {
        if counting() { add_alloc(); }
        unsafe { System.realloc(p, l, n) }
    }
}

#[global_allocator]
static GLOBAL: Counting = Counting;

#[test]
fn jog_step_is_alloc_free_on_both_profiles() {
    let so101 = ArmConfig::from_profile_file(concat!(env!("CARGO_MANIFEST_DIR"), "/profiles/so_arm101.json")).unwrap();
    for cfg in [ArmConfig::rebot_dm(), so101] {
        let snap = KinSnapshot::from_config(&cfg, Vec::new(), served_period_s(&cfg), Vec::new()).unwrap();
        let m = JogModel::from_snapshot(&snap).unwrap();
        let mut q = [0.0f64; 8];
        q[1] = -0.6;
        q[2] = 0.9;
        let twists: [[f64; 6]; 6] = [
            [0.05, 0.0, 0.0, 0.0, 0.0, 0.0],
            [0.0, 0.0, 0.0, 0.3, 0.2, 0.0],
            [10.0, -10.0, 10.0, 5.0, 5.0, 5.0],
            [0.0; 6],
            [f64::NAN, 0.0, 0.0, 0.0, 0.0, 0.0],
            [0.0, 0.1, -0.05, 0.0, 0.4, 0.0],
        ];
        let mut st = JogState::default();
        st.reseed(&m, &q);
        let mut statuses = 0u32;
        ALLOCS.store(0, Ordering::Relaxed);
        COUNTING.store(true, Ordering::Relaxed);
        for i in 0..300 {
            let tw = twists[i % twists.len()];
            let mut meas = *st.q_ref();
            meas[i % 5] += if i % 7 == 0 { 0.5 } else { 0.0 };
            let out = st.step(&m, &JogInput { q_meas: meas, echo: *st.q_ref(), twist: tw, frame: (i % 3) as u8, dt_s: 0.02, speed_scale: 1.0 });
            statuses |= 1 << out.status;
            if out.status <= 1 { st.commit(); }
            if i % 50 == 49 { st.reseed(&m, &q); }
        }
        // unseeded state
        st.fence();
        let _ = st.step(&m, &JogInput { q_meas: q, echo: q, twist: twists[0], frame: 0, dt_s: 0.02, speed_scale: 1.0 });
        COUNTING.store(false, Ordering::Relaxed);
        assert_eq!(ALLOCS.load(Ordering::Relaxed), 0, "arm_dof {}", cfg.arm_dof());
        assert!(statuses & 1 != 0 && statuses & (1 << 4) != 0, "statuses {statuses:#b}");
    }
}

#[test]
fn observation_model_rev_is_alloc_free() {
    // the production observation fill (SupervisorInner::fill_observation) of an RT-owned
    // supervisor with an exposed token
    let mut inner = armd::SupervisorInner::new(ArmConfig::rebot_dm());
    inner.rt_executor_owned = true;
    inner.tick(0.02);
    let hub = inner.core.hub().kin_model().clone();
    let hash = hub.active_kin_hash();
    assert_ne!(hash, 0);
    hub.set_hash_for_test(hash);
    let keepout = armd::keepout::Keepout::default();
    let zero = [0.0; 7];
    let boot = armd::rt_core::broker::BootId::process().0;
    let mut obs = armd::ArmObservation::blank_rt();
    inner.prewarm_observation_slots();
    inner.fill_observation(0.0, &mut obs); // warm the vectors
    let want = inner.core.hub().kin_model().observation_rev().unwrap();
    let wire = serde_json::Value::String(want.as_str().to_string());
    let bad = serde_json::Value::String("0000000000000abc-07-0123abcd".into());
    ALLOCS.store(0, Ordering::Relaxed);
    COUNTING.store(true, Ordering::Relaxed);
    for i in 0..100 {
        inner.fill_observation(f64::from(i) * 0.02, &mut obs);
        assert_eq!(hub.servo_kin_hash(Some(&wire)), Ok(hash));
        assert_eq!(hub.servo_kin_hash(Some(&bad)), Err("invalid_model_rev"));
        assert_eq!(
            armd::jog::content_hash::kin_content_hash(&inner.config, &keepout, &zero, 0.02f64.to_bits(), boot),
            hash,
        );
    }
    COUNTING.store(false, Ordering::Relaxed);
    assert_eq!(ALLOCS.load(Ordering::Relaxed), 0, "the observation fill allocated");
    assert_eq!(obs.model_rev.as_ref().map(|r| r.as_str().to_string()), Some(want.as_str().to_string()));
}
