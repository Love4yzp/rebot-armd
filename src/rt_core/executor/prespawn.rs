//! OS workers parked without access to the motor transport.

use super::PersistTestHooks;
use std::io;
use std::sync::mpsc;
use std::thread::{self, JoinHandle};

type Job = Box<dyn FnOnce() + Send>;

pub(crate) struct ParkedWorker {
    jobs: mpsc::Sender<Job>,
    thread: JoinHandle<()>,
}

impl ParkedWorker {
    pub(crate) fn spawn(name: &'static str, inject_failure: bool) -> io::Result<Self> {
        if inject_failure {
            return Err(io::Error::other(format!("simulated {name} spawn failure")));
        }
        let (jobs, incoming) = mpsc::channel::<Job>();
        let thread = thread::Builder::new().name(name.into()).spawn(move || {
            for job in incoming {
                job();
            }
        })?;
        Ok(Self { jobs, thread })
    }

    pub(crate) fn thread(&self) -> &thread::Thread {
        self.thread.thread()
    }

    pub(crate) fn start(self, job: impl FnOnce() + Send + 'static) -> io::Result<JoinHandle<()>> {
        self.jobs.send(Box::new(job)).map_err(|_| Self::exited())?;
        Ok(self.thread)
    }

    fn exited() -> io::Error {
        io::Error::other("parked startup worker exited before accepting work")
    }
}

/// Threads reserved before startup acquires any device lock or opens a transport.
#[doc(hidden)]
pub struct PrespawnedExecutor {
    pub(crate) control: ParkedWorker,
    pub(crate) persist: ParkedWorker,
    pub(crate) monitor: ParkedWorker,
    #[cfg(not(target_arch = "wasm32"))]
    pub(crate) safe_hold_drop: Option<ParkedWorker>,
}

impl PrespawnedExecutor {
    pub fn prespawn(hooks: &PersistTestHooks) -> io::Result<Self> {
        let spawn = |name, fail| {
            ParkedWorker::spawn(name, fail).map_err(|e| {
                io::Error::other(format!(
                    "failed to spawn {name}: {e}; check OS thread limits and retry RT executor startup"
                ))
            })
        };
        Ok(Self {
            control: spawn("armd-control", hooks.fail_control_spawn)?,
            persist: spawn("armd-persist", false)?,
            monitor: spawn("armd-rt-monitor", hooks.fail_monitor_spawn)?,
            #[cfg(not(target_arch = "wasm32"))]
            safe_hold_drop: Some(spawn("armd-safe-hold-drop", false)?),
        })
    }

    /// Execute the simulator's writer-session handshake before normal startup commissioning.
    #[doc(hidden)]
    pub fn bootstrap_transport<R: Send + 'static>(
        &self,
        bootstrap: impl FnOnce() -> io::Result<R> + Send + 'static,
    ) -> io::Result<R> {
        let (result, reply) = mpsc::sync_channel(1);
        self.control
            .jobs
            .send(Box::new(move || {
                let _ = result.send(bootstrap());
            }))
            .map_err(|_| ParkedWorker::exited())?;
        reply.recv().map_err(|_| ParkedWorker::exited())?
    }
}
