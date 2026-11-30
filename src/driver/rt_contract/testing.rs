//! Adapters for fixtures with no transport I/O.

use super::{AxisProbe, ProbeReport, TorqueReg};
use std::time::Instant;

/// An attributable startup answer for a disarmed in-memory arm.
pub fn disarmed_probe(out: &mut [AxisProbe]) -> ProbeReport {
    out.fill(AxisProbe::Answered {
        torque: TorqueReg::Off,
        fault: None,
        mode: None,
        position_fresh: false,
        at: Instant::now(),
    });
    ProbeReport::PASSIVE
}

/// Enables a fixture with lease enforcement disabled.
#[cfg(not(target_arch = "wasm32"))]
pub async fn arm_executor(handle: &crate::rt_core::executor::RtExecutorHandle) {
    use crate::rt_core::requests::lease::ConnectionHandle;

    let connection = ConnectionHandle::try_new(u64::MAX - 1, "fixture startup").unwrap();
    handle.open_connection_async(connection.id()).await.unwrap().unwrap();
    arm_executor_as(handle, connection.id()).await;
    handle.disconnect_connection_async(connection).await.unwrap();
}

/// Enables a fixture through the normal broker transition using its existing connection.
#[cfg(not(target_arch = "wasm32"))]
pub async fn arm_executor_as(handle: &crate::rt_core::executor::RtExecutorHandle, client: u64) {
    use crate::rt_core::broker::{ClientId, Outcome, Reply, TransitionOp};
    use crate::rt_core::executor::{MaintenanceOp, MaintenanceResult};
    use std::time::Duration;

    let MaintenanceResult::PlanningSnapshot(snapshot) = handle
        .call_maintenance_async(MaintenanceOp::PlanningSnapshot)
        .await
        .expect("fixture authority")
    else {
        panic!("fixture authority snapshot missing");
    };
    let timeout = Duration::from_secs(3);
    let reply = tokio::time::timeout(
        timeout,
        handle.submit_transition_async(
            ClientId(client),
            1,
            snapshot.authority,
            Instant::now() + timeout,
            TransitionOp::TorqueOn,
        ),
    )
    .await
    .expect("fixture enable timed out")
    .expect("submit fixture enable");
    assert!(matches!(reply, Reply::Terminal { outcome: Outcome::Completed, .. }), "{reply:?}");
}

/// Runs normal fixture enable while the test controls the release clock itself.
#[cfg(not(target_arch = "wasm32"))]
pub async fn arm_executor_stepped(
    handle: &crate::rt_core::executor::RtExecutorHandle,
    mut step: impl FnMut(),
) {
    let arm = arm_executor(handle);
    tokio::pin!(arm);
    for _ in 0..32 {
        tokio::select! {
            biased;
            () = &mut arm => return,
            () = tokio::time::sleep(std::time::Duration::from_millis(2)) => step(),
        }
    }
    panic!("fixture enable did not finish within 32 releases");
}

#[cfg(all(feature = "testing", not(target_arch = "wasm32")))]
mod post_ready {
    use crate::SupervisorInner;
    use std::sync::{
        Arc,
        atomic::{AtomicU8, Ordering},
    };
    use std::time::Instant;

    pub type FixtureSetupHook = Arc<dyn Fn(&mut SupervisorInner, Instant) + Send + Sync>;

    /// Installs synthetic fixture state on the writer after the test enables torque.
    pub struct PostReadySetup {
        state: Arc<AtomicU8>,
        hook: FixtureSetupHook,
    }

    impl PostReadySetup {
        pub fn new(install: impl Fn(&mut SupervisorInner, Instant) + Send + Sync + 'static) -> Self {
            let state = Arc::new(AtomicU8::new(0));
            let writer_state = Arc::clone(&state);
            let hook = Arc::new(move |core: &mut SupervisorInner, now| {
                if writer_state.load(Ordering::Acquire) == 1 {
                    install(core, now);
                    writer_state.store(2, Ordering::Release);
                }
            });
            Self { state, hook }
        }

        pub fn hook(&self) -> FixtureSetupHook {
            Arc::clone(&self.hook)
        }

        pub fn request(&self) {
            assert_eq!(self.state.swap(1, Ordering::AcqRel), 0);
        }

        pub fn applied(&self) -> bool {
            self.state.load(Ordering::Acquire) == 2
        }

        pub fn apply_stepped(&self, release: impl FnOnce()) {
            self.request();
            release();
            assert!(self.applied(), "fixture setup did not run on the writer");
        }
    }
}

#[cfg(all(feature = "testing", not(target_arch = "wasm32")))]
pub use post_ready::{FixtureSetupHook, PostReadySetup};

/// Implement the adapter for an in-memory driver. Use the `accessors` arm
/// inside its existing `ArmDriver` implementation. For a fixture whose test
/// explicitly exercises a different startup state, supply a probe method.
#[macro_export]
macro_rules! memory_rt_ext {
    (accessors) => {
        fn rt_ext(&self) -> Option<&dyn $crate::driver::rt_contract::RtDriverExt> {
            Some(self)
        }

        fn rt_ext_mut(&mut self) -> Option<&mut dyn $crate::driver::rt_contract::RtDriverExt> {
            Some(self)
        }
    };
    ($driver:ty) => {
        $crate::memory_rt_ext!(
            $driver,
            |_: &mut $driver, _, out| $crate::driver::rt_contract::testing::disarmed_probe(out)
        );
    };
    ($driver:ty, $probe:expr) => {
        impl $crate::driver::rt_contract::RtDriverExt for $driver {
            fn rt_io_bounds(&self) -> $crate::driver::rt_contract::RtIoBounds {
                use $crate::driver::rt_contract::{
                    ExemptTxBound, ExemptTxClass, IoUnit, RtIoBounds,
                };
                RtIoBounds {
                    unit: IoUnit::CanFrame,
                    max_tx_per_release: 0,
                    max_rx_per_release: 0,
                    worst_unit_time: std::time::Duration::from_nanos(1),
                    axis_watchdog: None,
                    stall_limit: std::time::Duration::from_millis(100),
                    evidence_reads_required: 1,
                    exempt_tx: [ExemptTxBound::default(); ExemptTxClass::COUNT],
                }
            }

            fn begin_release(&mut self, _: $crate::driver::rt_contract::ReleaseIo) {}

            fn end_release(&mut self) -> $crate::driver::rt_contract::ReleaseIoUsed {
                $crate::driver::rt_contract::ReleaseIoUsed {
                    rx: 0,
                    tx: 0,
                    rx_drained: true,
                }
            }

            fn torque_evidence_into(
                &self,
                _: &mut [$crate::driver::rt_contract::TorqueEvidence],
            ) -> usize {
                0
            }

            fn startup_probe(
                &mut self,
                deadline: std::time::Instant,
                out: &mut [$crate::driver::rt_contract::AxisProbe],
            ) -> $crate::driver::rt_contract::ProbeReport {
                ($probe)(self, deadline, out)
            }

            fn write_stop_hold(
                &mut self,
                hold: &[$crate::driver::JointTarget],
            ) -> Result<$crate::driver::rt_contract::StopOutput, $crate::driver::ArmDriverError>
            {
                $crate::driver::ArmDriver::write_estop_hold(self, hold)?;
                let mask =
                    (1u64.checked_shl(hold.len().min(64) as u32).unwrap_or(0)).wrapping_sub(1);
                Ok($crate::driver::rt_contract::StopOutput::Sent { mask })
            }
        }
    };
}

pub use crate::memory_rt_ext;

/// Lets a simulated transport in an integration test use the same first-submission gate.
pub fn submit_release_for_testing<T>(
    estop: &crate::rt_core::urgent::SafeHoldReleasePermit<'_>,
    submit: impl FnOnce() -> T,
) -> Result<T, crate::driver::ArmDriverError> {
    crate::driver::release_submission::submit(estop, submit, |_| false)
}

#[cfg(test)]
mod tests {
    #[test]
    fn memory_adapter_is_confined_to_test_sources() {
        use std::path::Path;

        fn scan(dir: &Path, root: &Path) {
            for entry in std::fs::read_dir(dir).unwrap() {
                let path = entry.unwrap().path();
                if path.is_dir() {
                    scan(&path, root);
                } else if path.extension().is_some_and(|ext| ext == "rs") {
                    let relative = path.strip_prefix(root).unwrap().to_str().unwrap();
                    let source = std::fs::read_to_string(&path).unwrap();
                    // Assemble the name so this check does not match itself.
                    let macro_name = concat!("memory_", "rt_ext");
                    if !source.contains(macro_name) {
                        continue;
                    }
                    match relative {
                        "driver/rt_contract/testing.rs"
                        | "supervisor/observation_snapshot_tests.rs"
                        | "supervisor/driver_transitions/panic_disable_tests.rs"
                        | "mock_startup_driver.rs" => {}
                        "main.rs" => {
                            for (previous, line) in source.lines().zip(source.lines().skip(1)) {
                                if line.contains(macro_name) {
                                    assert_eq!(previous.trim(), "#[cfg(feature = \"testing\")]");
                                }
                            }
                        }
                        _ => panic!("memory adapter referenced from {relative}"),
                    }
                }
            }
        }

        let src = Path::new(env!("CARGO_MANIFEST_DIR")).join("src");
        for (file, declaration) in [
            ("driver/rt_contract.rs", "#[cfg(any(test, feature = \"testing\"))]\npub mod testing;"),
            ("main.rs", "#[cfg(all(target_os = \"linux\", feature = \"testing\"))]\nmod mock_startup_driver;"),
            ("supervisor.rs", "#[cfg(test)]\nmod observation_snapshot_tests;"),
            ("supervisor/driver_transitions/mod.rs", "#[cfg(test)]\nmod panic_disable_tests;"),
        ] {
            assert!(std::fs::read_to_string(src.join(file)).unwrap().contains(declaration), "{file}");
        }
        scan(&src, &src);
    }
}
