//! Exclusive custody of a physical transport for cooperating armd processes.

use std::fs::{File, OpenOptions};
use std::io::{self, Write};
use std::os::fd::AsRawFd;
#[cfg(target_os = "linux")]
use std::os::unix::fs::{FileTypeExt, MetadataExt};
use std::os::unix::fs::OpenOptionsExt;
use std::path::Path;
use std::time::{Duration, Instant};

use crate::transport::{BoundedIoError, DriverClock, Transport, TransportError};

pub struct StartupDeviceLock(File);

impl StartupDeviceLock {
    #[cfg(target_os = "linux")]
    pub fn can(interface: &str) -> io::Result<Self> {
        let name = std::ffi::CString::new(interface)?;
        // SAFETY: name is a valid NUL-terminated string for the duration of the call.
        let index = unsafe { libc::if_nametoindex(name.as_ptr()) };
        if index == 0 {
            let error = io::Error::last_os_error();
            return Err(io::Error::new(
                error.kind(),
                format!("Cannot resolve CAN interface {interface}: {error}"),
            ));
        }
        Self::acquire(&can_lock_key(Path::new("/proc/thread-self/ns/net"), index)?, interface)
    }

    pub fn sim(peer: std::net::SocketAddr) -> io::Result<Self> {
        let peer = match peer {
            std::net::SocketAddr::V6(v6) => v6.ip().to_ipv4_mapped()
                .map_or(peer, |ip| std::net::SocketAddr::new(ip.into(), v6.port())),
            _ => peer,
        };
        // The simulator also runs as an unprivileged daemon. A fixed directory keeps
        // cooperating processes on one key even if they have different TMPDIR values.
        Self::acquire_at(Path::new("/tmp"), &format!("sim-{peer}"), &peer.to_string())
    }

    #[cfg(target_os = "linux")]
    pub fn serial(path: &str) -> io::Result<Self> {
        let metadata = std::fs::metadata(path)?;
        if !metadata.file_type().is_char_device() {
            return Err(io::Error::new(
                io::ErrorKind::InvalidInput,
                format!("{path} is not a character device"),
            ));
        }
        Self::acquire(&format!("serial-{}", metadata.rdev()), path)
    }

    #[cfg(target_os = "linux")]
    fn acquire(key: &str, device: &str) -> io::Result<Self> {
        Self::acquire_at(Path::new("/run"), key, device)
    }

    #[doc(hidden)]
    #[cfg(all(target_os = "linux", feature = "testing"))]
    pub fn serial_at_for_test(directory: &Path, path: &str) -> io::Result<Self> {
        let metadata = std::fs::metadata(path)?;
        Self::acquire_at(directory, &format!("serial-{}", metadata.rdev()), path)
    }

    fn acquire_at(directory: &Path, key: &str, device: &str) -> io::Result<Self> {
        let path = directory.join(format!("armd-{key}.lock"));
        let mut file = OpenOptions::new()
            .read(true)
            .write(true)
            .create(true)
            .truncate(false)
            .mode(0o644)
            .custom_flags(libc::O_CLOEXEC | libc::O_NOFOLLOW)
            .open(&path)?;
        // SAFETY: file owns a live descriptor. flock neither transfers nor closes it.
        if unsafe { libc::flock(file.as_raw_fd(), libc::LOCK_EX | libc::LOCK_NB) } != 0 {
            let error = io::Error::last_os_error();
            if error.kind() != io::ErrorKind::WouldBlock {
                return Err(error);
            }
            let contents = std::fs::read_to_string(&path).unwrap_or_default();
            let pid = contents.trim().parse::<u32>().ok();
            let pid = pid.map_or_else(|| "unknown".into(), |pid| pid.to_string());
            return Err(io::Error::new(
                io::ErrorKind::WouldBlock,
                format!("An armd instance holds {device} (PID {pid}). Complete safe release and stop that instance first."),
            ));
        }
        file.set_len(0)?;
        writeln!(file, "{}", std::process::id())?;
        Ok(Self(file))
    }

    pub fn into_file(self) -> File {
        self.0
    }

    pub fn open<T, E>(self, open: impl FnOnce() -> Result<T, E>) -> Result<LockedTransport<T>, E> {
        Ok(LockedTransport {
            transport: open()?,
            _lock: self.0,
        })
    }
}

/// Lock key of a CAN interface. A kernel built without network namespaces (the reCamera
/// SG2002 image has `CONFIG_NAMESPACES` unset) has no `ns/net` entry: every process then
/// shares the one network stack, so the interface index alone identifies the device.
#[cfg(target_os = "linux")]
fn can_lock_key(netns: &Path, index: u32) -> io::Result<String> {
    match std::fs::metadata(netns) {
        Ok(ns) => Ok(format!("can-{}-{}-{index}", ns.dev(), ns.ino())),
        Err(e) if e.kind() == io::ErrorKind::NotFound => Ok(format!("can-nonetns-{index}")),
        Err(e) => Err(e),
    }
}

#[cfg(all(test, target_os = "linux"))]
mod can_key_tests {
    use super::*;

    #[test]
    fn a_kernel_without_network_namespaces_keys_the_lock_by_interface_index() {
        let missing = Path::new("/proc/thread-self/ns/armd-test-no-such-namespace");
        assert_eq!(can_lock_key(missing, 4).unwrap(), "can-nonetns-4");
    }

    #[test]
    fn a_network_namespace_is_part_of_the_lock_key() {
        let key = can_lock_key(Path::new("/proc/self/ns/net"), 4).unwrap();
        assert!(key.starts_with("can-") && key.ends_with("-4") && key != "can-nonetns-4", "{key}");
    }
}

/// The transport field is dropped first, including when the writer is detached.
pub struct LockedTransport<T> {
    transport: T,
    _lock: File,
}

impl<T: Transport> Transport for LockedTransport<T> {
    fn clock(&self) -> Option<std::sync::Arc<dyn DriverClock>> {
        self.transport.clock()
    }

    fn supports_bounded_io(&self) -> bool {
        self.transport.supports_bounded_io()
    }

    fn write_bounded_fenced(
        &mut self,
        buf: &[u8],
        deadline: Instant,
        pre_write_check: &mut dyn FnMut() -> bool,
    ) -> Result<(), BoundedIoError> {
        self.transport.write_bounded_fenced(buf, deadline, pre_write_check)
    }

    fn read_bounded(&mut self, buf: &mut [u8], deadline: Instant) -> Result<usize, BoundedIoError> {
        self.transport.read_bounded(buf, deadline)
    }

    fn read_bounded_fenced(
        &mut self,
        buf: &mut [u8],
        deadline: Instant,
        pre_read_check: &mut dyn FnMut() -> bool,
    ) -> Result<usize, BoundedIoError> {
        self.transport.read_bounded_fenced(buf, deadline, pre_read_check)
    }

    fn try_read_nonblocking(&mut self, buf: &mut [u8]) -> Result<usize, BoundedIoError> {
        self.transport.try_read_nonblocking(buf)
    }

    fn tx_wire_budget(&self, len: usize) -> Duration {
        self.transport.tx_wire_budget(len)
    }

    fn tx_wire_min_time(&self, len: usize) -> Duration {
        self.transport.tx_wire_min_time(len)
    }

    fn tx_outq_bytes(&self) -> Option<usize> {
        self.transport.tx_outq_bytes()
    }

    fn clear_input_nonblocking(&mut self) -> Result<(), BoundedIoError> {
        self.transport.clear_input_nonblocking()
    }

    fn read(&mut self, buf: &mut [u8]) -> Result<usize, TransportError> {
        self.transport.read(buf)
    }

    fn write(&mut self, buf: &[u8]) -> Result<usize, TransportError> {
        self.transport.write(buf)
    }

    fn flush(&mut self) -> Result<(), TransportError> {
        self.transport.flush()
    }

    fn clear_input_buffer(&mut self) {
        self.transport.clear_input_buffer()
    }

    fn clears_input_buffer(&self) -> bool {
        self.transport.clears_input_buffer()
    }

    fn write_all(&mut self, buf: &[u8]) -> Result<(), TransportError> {
        self.transport.write_all(buf)
    }

    fn read_exact(&mut self, buf: &mut [u8]) -> Result<(), TransportError> {
        self.transport.read_exact(buf)
    }
}
