//! Exclusive custody of a physical transport for cooperating armd processes.

use std::fs::{File, OpenOptions};
use std::io::{self, Write};
use std::os::fd::AsRawFd;
use std::os::unix::fs::{FileTypeExt, MetadataExt, OpenOptionsExt};
use std::path::Path;

use crate::transport::{
    CanFrame, CanRxTime, CanTransport, DriverClock, RxClockSample, Transport, TransportError,
};

pub struct StartupDeviceLock(File);

impl StartupDeviceLock {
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
        let namespace = std::fs::metadata("/proc/thread-self/ns/net")?;
        Self::acquire(
            &format!("can-{}-{}-{index}", namespace.dev(), namespace.ino()),
            interface,
        )
    }

    pub fn sim(peer: std::net::SocketAddr) -> io::Result<Self> {
        let peer = match peer {
            std::net::SocketAddr::V6(v6) => v6.ip().to_ipv4_mapped()
                .map_or(peer, |ip| std::net::SocketAddr::new(ip.into(), v6.port())),
            _ => peer,
        };
        Self::acquire(&format!("sim-{peer}"), &peer.to_string())
    }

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

    fn acquire(key: &str, device: &str) -> io::Result<Self> {
        Self::acquire_at(Path::new("/run"), key, device)
    }

    #[doc(hidden)]
    #[cfg(feature = "testing")]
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

/// The transport field is dropped first, including when the writer is detached.
pub struct LockedTransport<T> {
    transport: T,
    _lock: File,
}

impl<T: Transport> Transport for LockedTransport<T> {
    fn clock(&self) -> Option<std::sync::Arc<dyn DriverClock>> {
        self.transport.clock()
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

impl<T: CanTransport> CanTransport for LockedTransport<T> {
    fn clock(&self) -> Option<std::sync::Arc<dyn DriverClock>> {
        self.transport.clock()
    }

    fn rx_clock_now(&self) -> Option<CanRxTime> {
        self.transport.rx_clock_now()
    }

    fn rx_clock_sample(&self) -> Option<RxClockSample> {
        self.transport.rx_clock_sample()
    }

    fn transmit(&mut self, frame: &CanFrame) -> Result<(), TransportError> {
        self.transport.transmit(frame)
    }

    fn receive(&mut self) -> Result<CanFrame, TransportError> {
        self.transport.receive()
    }

    fn receive_timestamped(
        &mut self,
    ) -> Result<(CanFrame, Option<std::time::Instant>), TransportError> {
        self.transport.receive_timestamped()
    }

    fn receive_with_rx_time(&mut self) -> Result<(CanFrame, Option<CanRxTime>), TransportError> {
        self.transport.receive_with_rx_time()
    }

    fn flush(&mut self) -> Result<(), TransportError> {
        self.transport.flush()
    }

    fn supports_bounded_flush(&self) -> bool {
        self.transport.supports_bounded_flush()
    }

    fn flush_is_noop(&self) -> bool {
        self.transport.flush_is_noop()
    }

    fn supports_nonblocking_rt(&self) -> bool {
        self.transport.supports_nonblocking_rt()
    }
}
