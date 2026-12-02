//! `JogState::step` / `commit` / `reseed` make no heap allocation (wasm-jog-spec A1), on the
//! built-in B601-DM model and the SO-ARM101 URDF chain, across OK, singular, limited, refused,
//! branch and invalid-input steps.

use std::alloc::{GlobalAlloc, Layout, System};
use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};

use armd::jog::snapshot::{served_period_s, JogModel, KinSnapshot};
use armd::jog::{JogInput, JogState};
use armd::model::ArmConfig;

struct Counting;
static COUNTING: AtomicBool = AtomicBool::new(false);
static ALLOCS: AtomicUsize = AtomicUsize::new(0);

// SAFETY: delegates to System with the original arguments; the counters never allocate.
unsafe impl GlobalAlloc for Counting {
    unsafe fn alloc(&self, l: Layout) -> *mut u8 {
        if COUNTING.load(Ordering::Relaxed) { ALLOCS.fetch_add(1, Ordering::Relaxed); }
        unsafe { System.alloc(l) }
    }
    unsafe fn dealloc(&self, p: *mut u8, l: Layout) {
        if COUNTING.load(Ordering::Relaxed) { ALLOCS.fetch_add(1, Ordering::Relaxed); }
        unsafe { System.dealloc(p, l) }
    }
    unsafe fn realloc(&self, p: *mut u8, l: Layout, n: usize) -> *mut u8 {
        if COUNTING.load(Ordering::Relaxed) { ALLOCS.fetch_add(1, Ordering::Relaxed); }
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
    let rt = tokio::runtime::Builder::new_current_thread().enable_all().build().unwrap();
    let _g = rt.enter();
    let sup = armd::ArmSupervisor::new(ArmConfig::rebot_dm());
    assert!(sup.kin_model(true).is_some());
    let hub = std::sync::Arc::clone(sup.hub().kin_model());
    ALLOCS.store(0, Ordering::Relaxed);
    COUNTING.store(true, Ordering::Relaxed);
    let mut n = 0;
    for _ in 0..100 {
        n += hub.observation_rev().map_or(0, |r| r.as_str().len());
    }
    COUNTING.store(false, Ordering::Relaxed);
    assert_eq!(ALLOCS.load(Ordering::Relaxed), 0);
    assert!(n > 0);
}
