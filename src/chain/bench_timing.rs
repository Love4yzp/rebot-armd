//! Timing boundaries for the in-process RT release benchmark.

use std::cell::Cell;
use std::time::{Duration, Instant};

#[derive(Clone, Copy)]
struct State {
    boundary: Instant,
    non_sweep: Duration,
    sweep: Duration,
}

thread_local! {
    static STATE: Cell<Option<State>> = const { Cell::new(None) };
}

pub struct ReleaseTiming {
    pub start: Instant,
    pub end: Instant,
    pub non_sweep: Duration,
    pub sweep: Duration,
}

/// Measure intervals of a single release on the calling thread.
pub fn measure_release<T>(release: impl FnOnce() -> T) -> (T, ReleaseTiming) {
    struct Reset;
    impl Drop for Reset {
        fn drop(&mut self) {
            STATE.with(|slot| slot.set(None));
        }
    }

    let start = STATE.with(|slot| {
        assert!(slot.get().is_none(), "nested benchmark release");
        let start = Instant::now();
        slot.set(Some(State {
            boundary: start,
            non_sweep: Duration::ZERO,
            sweep: Duration::ZERO,
        }));
        start
    });
    let _reset = Reset;
    let result = release();
    let end = Instant::now();
    let state = STATE.with(|slot| slot.take().expect("benchmark release timing active"));
    (
        result,
        ReleaseTiming {
            start,
            end,
            non_sweep: state.non_sweep + (end - state.boundary),
            sweep: state.sweep,
        },
    )
}

pub(super) struct SweepTiming(bool);

/// Pause non-sweep timing for the adaptive traversal, including all early returns.
pub(super) fn begin_sweep() -> SweepTiming {
    SweepTiming(STATE.with(|slot| {
        let Some(mut state) = slot.take() else {
            return false;
        };
        let now = Instant::now();
        state.non_sweep += now - state.boundary;
        state.boundary = now;
        slot.set(Some(state));
        true
    }))
}

impl Drop for SweepTiming {
    fn drop(&mut self) {
        if self.0 {
            let now = Instant::now();
            STATE.with(|slot| {
                let mut state = slot.take().expect("benchmark sweep timing active");
                state.sweep += now - state.boundary;
                state.boundary = now;
                slot.set(Some(state));
            });
        }
    }
}
