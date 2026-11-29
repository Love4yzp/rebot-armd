#![cfg(all(target_os = "linux", feature = "testing"))]

use std::cell::Cell;
use std::io;
use std::os::unix::fs::symlink;
use std::path::Path;

use armd::rt_core::executor::StartupDeviceLock;

struct FakeTransport<'a> {
    directory: &'a Path,
    closed: &'a Cell<bool>,
}

impl Drop for FakeTransport<'_> {
    fn drop(&mut self) {
        let error = StartupDeviceLock::serial_at_for_test(self.directory, "/dev/null")
            .err()
            .expect("transport still owns the device lock during final close");
        assert_eq!(error.kind(), io::ErrorKind::WouldBlock);
        self.closed.set(true);
    }
}

#[test]
fn serial_alias_contender_cannot_open_or_transmit_until_final_close() {
    let directory = tempfile::tempdir().unwrap();
    let alias = directory.path().join("serial-alias");
    symlink("/dev/null", &alias).unwrap();
    let first_closed = Cell::new(false);
    let first = StartupDeviceLock::serial_at_for_test(directory.path(), "/dev/null")
        .unwrap()
        .open(|| {
            Ok::<_, io::Error>(FakeTransport {
                directory: directory.path(),
                closed: &first_closed,
            })
        })
        .unwrap();

    let child = std::process::Command::new(std::env::current_exe().unwrap())
        .args(["--exact", "lock_contender", "--nocapture"])
        .env("ARMD_T7_LOCK_DIR", directory.path())
        .env("ARMD_T7_LOCK_PID", std::process::id().to_string())
        .output()
        .unwrap();
    assert!(
        child.status.success(),
        "{}",
        String::from_utf8_lossy(&child.stderr)
    );
    assert!(String::from_utf8_lossy(&child.stdout).contains("opens=0 tx=0"));

    drop(first);
    assert!(first_closed.get());
    assert!(
        StartupDeviceLock::serial_at_for_test(directory.path(), alias.to_str().unwrap()).is_ok()
    );
}

#[test]
fn lock_contender() {
    let Some(directory) = std::env::var_os("ARMD_T7_LOCK_DIR") else {
        return;
    };
    let directory = Path::new(&directory);
    let alias = directory.join("serial-alias");
    let opens = Cell::new(0);
    let tx = Cell::new(0);
    let result = StartupDeviceLock::serial_at_for_test(directory, alias.to_str().unwrap())
        .and_then(|lock| {
            lock.open(|| {
                opens.set(opens.get() + 1);
                tx.set(tx.get() + 1);
                Ok::<_, io::Error>(())
            })
        });
    let error = result.err().expect("second process must be refused");
    assert_eq!(error.kind(), io::ErrorKind::WouldBlock);
    assert!(error.to_string().contains(&format!(
        "PID {}",
        std::env::var("ARMD_T7_LOCK_PID").unwrap()
    )));
    assert_eq!((opens.get(), tx.get()), (0, 0));
    println!("opens={} tx={}", opens.get(), tx.get());
}
