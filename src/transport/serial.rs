pub mod half_duplex;

pub use half_duplex::{
    HalfDuplexDiagnostics, HalfDuplexOps, HalfDuplexProfile, HalfDuplexRecoveryState,
    HalfDuplexState, HALF_DUPLEX_QUALIFICATION,
};

use std::io::{Read, Write};
use std::time::Duration;
#[cfg(target_os = "linux")]
use std::time::Instant;
use serde::{Deserialize, Serialize};
#[cfg(target_os = "linux")]
use crate::transport::BoundedIoError;
use crate::transport::{AsyncTransport, Transport, TransportError};

/// Conservative UART FIFO / RS-485 turnaround allowance for generic serial ports (bench-tunable).
pub const DEFAULT_UART_TX_FIFO_ALLOWANCE: Duration = Duration::from_micros(100);
/// Minimum modeled FIFO / SPI turnaround allowance for SC16IS752 (`/dev/ttySC*`).
pub const DEFAULT_SC16IS752_TX_FIFO_ALLOWANCE: Duration = Duration::from_micros(700);
const SC16IS752_FIFO_BYTES: usize = 64;
const SC16IS752_TURNAROUND_MARGIN: Duration = Duration::from_micros(60);

/// Wire transmission duration for `len` bytes at 8N1 (10 bits/byte) for `baud_rate`.
#[inline]
pub fn serial_wire_time(len: usize, baud_rate: u32) -> Duration {
    if len == 0 {
        return Duration::ZERO;
    }
    let ns = (len as u64)
        .saturating_mul(10_000_000_000)
        .div_ceil(u64::from(baud_rate.max(1)));
    Duration::from_nanos(ns)
}

#[cfg(target_os = "linux")]
#[inline]
fn raw_last_errno() -> i32 {
    std::io::Error::last_os_error()
        .raw_os_error()
        .unwrap_or(libc::EIO)
}

#[cfg(target_os = "linux")]
#[repr(C)]
#[derive(Debug, Default, Copy, Clone)]
struct SerialRs485 {
    flags: u32,
    delay_rts_before_send: u32,
    delay_rts_after_send: u32,
    padding: [u32; 5],
}

#[cfg(target_os = "linux")]
const TIOCGRS485: libc::c_ulong = 0x542E;
#[cfg(target_os = "linux")]
const TIOCSRS485: libc::c_ulong = 0x542F;
#[cfg(target_os = "linux")]
const SER_RS485_ENABLED: u32 = 1 << 0;
#[cfg(target_os = "linux")]
const SER_RS485_RTS_ON_SEND: u32 = 1 << 1;
#[cfg(target_os = "linux")]
const SER_RS485_RTS_AFTER_SEND: u32 = 1 << 2;

/// Configuration for opening a serial port transport
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SerialTransportConfig {
    /// Port path, e.g. "/dev/ttyUSB0", "/dev/cu.usbserial-110", "COM3"
    pub port: String,
    /// Baud rate, standard e.g. 115200, 1000000 (1 Mbps)
    pub baud_rate: u32,
    /// Read/write timeout duration
    pub timeout: Duration,
    /// Enable 1ms low-latency optimization (for FTDI/POSIX/Windows)
    pub low_latency_1ms: bool,
    /// RS-485 RTS-on-send control (None = auto: enabled iff port starts with "/dev/ttySC")
    #[serde(default)]
    pub rs485_rts_on_send: Option<bool>,
}

impl SerialTransportConfig {
    pub fn is_tty_sc(&self) -> bool {
        self.port.starts_with("/dev/ttySC")
    }

    pub fn resolve_rs485_rts_on_send(&self) -> bool {
        self.rs485_rts_on_send.unwrap_or_else(|| self.is_tty_sc())
    }

    /// Modeled time for bytes hidden from `TIOCOUTQ` and adapter turnaround.
    pub fn default_tx_fifo_allowance(&self) -> Duration {
        if self.is_tty_sc() {
            serial_wire_time(SC16IS752_FIFO_BYTES, self.baud_rate)
                .saturating_add(SC16IS752_TURNAROUND_MARGIN)
                .max(DEFAULT_SC16IS752_TX_FIFO_ALLOWANCE)
        } else {
            DEFAULT_UART_TX_FIFO_ALLOWANCE
        }
    }
}

impl Default for SerialTransportConfig {
    fn default() -> Self {
        Self {
            port: String::new(),
            baud_rate: 115_200,
            timeout: Duration::from_millis(1),
            low_latency_1ms: true,
            rs485_rts_on_send: None,
        }
    }
}

/// Hardware serial port transport wrapping `serialport::SerialPort`
pub struct SerialTransport {
    port: Box<dyn serialport::SerialPort>,
    config: SerialTransportConfig,
    tx_fifo_allowance: Duration,
    #[cfg(target_os = "linux")]
    raw_fd: std::os::unix::io::RawFd,
    #[cfg(target_os = "linux")]
    nonblocking_active: bool,
    #[cfg(target_os = "linux")]
    half_duplex: HalfDuplexState,
    // Dropped after `port` so the serial descriptor closes before releasing the startup device lock.
    _device_lock: Option<std::fs::File>,
}

impl SerialTransport {
    /// Open a serial port with custom configuration
    pub fn open(config: SerialTransportConfig) -> Result<Self, TransportError> {
        let normalized_port = Self::normalize_port_path(&config.port);

        let builder = serialport::new(&normalized_port, config.baud_rate)
            .data_bits(serialport::DataBits::Eight)
            .parity(serialport::Parity::None)
            .stop_bits(serialport::StopBits::One)
            .flow_control(serialport::FlowControl::None)
            .timeout(config.timeout);

        #[cfg(target_os = "linux")]
        let (port, fd) = {
            use std::os::unix::io::AsRawFd;
            let native_port = builder.open_native().map_err(|e| {
                TransportError::Serial(format!(
                    "Failed to open serial port {}: {}",
                    normalized_port, e
                ))
            })?;
            let fd = native_port.as_raw_fd();
            let boxed: Box<dyn serialport::SerialPort> = Box::new(native_port);
            (boxed, fd)
        };

        #[cfg(not(target_os = "linux"))]
        let port = builder.open().map_err(|e| {
            TransportError::Serial(format!(
                "Failed to open serial port {}: {}",
                normalized_port, e
            ))
        })?;

        let _ = port.clear_break();
        let _ = port.clear(serialport::ClearBuffer::Input);

        #[cfg(target_os = "linux")]
        {
            let rs485_needed = config.resolve_rs485_rts_on_send();
            if rs485_needed {
                let mut rs485 = SerialRs485::default();
                if unsafe { libc::ioctl(fd, TIOCGRS485 as _, &mut rs485) } < 0 {
                    rs485 = SerialRs485::default();
                }
                rs485.flags = (rs485.flags & !SER_RS485_RTS_AFTER_SEND) | SER_RS485_ENABLED | SER_RS485_RTS_ON_SEND;
                rs485.delay_rts_before_send = 0;
                rs485.delay_rts_after_send = 0;
                let rc = unsafe { libc::ioctl(fd, TIOCSRS485 as _, &rs485) };
                if rc < 0 {
                    let err = std::io::Error::last_os_error();
                    return Err(TransportError::Serial(format!(
                        "Failed to configure RS-485 (TIOCSRS485) on {}: {}",
                        normalized_port, err
                    )));
                }
            } else if config.rs485_rts_on_send == Some(false) {
                let mut rs485 = SerialRs485::default();
                let rc = unsafe { libc::ioctl(fd, TIOCGRS485 as _, &mut rs485) };
                if rc == 0 && (rs485.flags & SER_RS485_ENABLED) != 0 {
                    rs485.flags &= !(SER_RS485_ENABLED | SER_RS485_RTS_ON_SEND | SER_RS485_RTS_AFTER_SEND);
                    let rc_set = unsafe { libc::ioctl(fd, TIOCSRS485 as _, &rs485) };
                    if rc_set < 0 {
                        let err = std::io::Error::last_os_error();
                        return Err(TransportError::Serial(format!(
                            "Failed to disable RS-485 (TIOCSRS485) on {}: {}",
                            normalized_port, err
                        )));
                    }
                }
            }

            if config.low_latency_1ms {
                Self::apply_low_latency_fd(fd);
            }
        }

        let tx_fifo_allowance = config.default_tx_fifo_allowance();

        Ok(Self {
            port,
            config,
            tx_fifo_allowance,
            #[cfg(target_os = "linux")]
            raw_fd: fd,
            #[cfg(target_os = "linux")]
            nonblocking_active: false,
            #[cfg(target_os = "linux")]
            half_duplex: HalfDuplexState::new(HalfDuplexProfile::fashionstar_unqualified()),
            _device_lock: None,
        })
    }

    /// Open a serial port while retaining an exclusive startup device lock file until drop.
    pub fn open_locked(
        config: SerialTransportConfig,
        lock: std::fs::File,
    ) -> Result<Self, TransportError> {
        Ok(Self::open(config)?.with_device_lock(lock))
    }

    /// Attach an exclusive startup device lock file to be released after the serial port closes.
    pub fn with_device_lock(mut self, lock: std::fs::File) -> Self {
        self._device_lock = Some(lock);
        self
    }

    /// Open a serial port with default 1ms timeout and low-latency enabled
    pub fn open_default(port: &str, baud_rate: u32) -> Result<Self, TransportError> {
        Self::open(SerialTransportConfig {
            port: port.to_string(),
            baud_rate,
            timeout: Duration::from_millis(1),
            low_latency_1ms: true,
            rs485_rts_on_send: None,
        })
    }

    /// Normalizes port names across platforms:
    /// - On macOS/Darwin, prefers `/dev/cu.*` instead of `/dev/tty.*` to avoid carrier-detect blocking
    pub fn normalize_port_path(raw_port: &str) -> String {
        #[cfg(target_os = "macos")]
        {
            if raw_port.starts_with("/dev/tty.") {
                return raw_port.replacen("/dev/tty.", "/dev/cu.", 1);
            }
        }
        raw_port.to_string()
    }

    #[cfg(target_os = "linux")]
    fn apply_low_latency_fd(fd: std::os::unix::io::RawFd) {
        #[repr(C)]
        struct SerialStruct {
            line_type: libc::c_int,
            line: libc::c_int,
            port: libc::c_uint,
            irq: libc::c_int,
            flags: libc::c_int,
            xmit_fifo_size: libc::c_int,
            custom_divisor: libc::c_int,
            baud_base: libc::c_int,
            close_delay: libc::c_ushort,
            io_type: libc::c_char,
            reserved_char: [libc::c_char; 1],
            hub6: libc::c_int,
            closing_wait: libc::c_ushort,
            closing_wait2: libc::c_ushort,
            iomem_base: *mut libc::c_uchar,
            iomem_reg_shift: libc::c_ushort,
            port_high: libc::c_int,
            iomap_base: libc::c_ulong,
        }

        const TIOCGSERIAL: libc::c_ulong = 0x541E;
        const TIOCSSERIAL: libc::c_ulong = 0x541F;
        const ASYNC_LOW_LATENCY: libc::c_int = 0x2000;

        let mut ss: SerialStruct = unsafe { std::mem::zeroed() };
        let rc = unsafe { libc::ioctl(fd, TIOCGSERIAL as _, &mut ss) };
        if rc == 0 {
            ss.flags |= ASYNC_LOW_LATENCY;
            // Best effort: drivers without TIOCSSERIAL support keep their default latency.
            let _ = unsafe { libc::ioctl(fd, TIOCSSERIAL as _, &ss) };
        }
    }

    /// Number of bytes available to read immediately in the OS buffer
    pub fn bytes_to_read(&self) -> Result<u32, TransportError> {
        self.port
            .bytes_to_read()
            .map_err(|e| TransportError::Serial(e.to_string()))
    }

    /// Reference to configuration
    pub fn config(&self) -> &SerialTransportConfig {
        &self.config
    }

    /// Check if port name is a SC16IS752 port (/dev/ttySC*)
    pub fn is_tty_sc(&self) -> bool {
        self.config.is_tty_sc()
    }

    /// Port name
    pub fn port_name(&self) -> &str {
        &self.config.port
    }

    /// Configured hardware FIFO / RS-485 turnaround allowance added to wire time in `write_bounded`.
    pub fn tx_fifo_allowance(&self) -> Duration {
        self.tx_fifo_allowance
    }

    /// Override the hardware FIFO / turnaround allowance (e.g. from bench measurements or tests).
    pub fn with_tx_fifo_allowance(mut self, allowance: Duration) -> Self {
        self.tx_fifo_allowance = allowance;
        self
    }

    /// Configure the half-duplex timing profile (`doc_based_unqualified`) used by
    /// [`Self::half_duplex_read`], [`Self::half_duplex_write`], and [`Self::half_duplex_recover`].
    #[cfg(target_os = "linux")]
    pub fn with_half_duplex_profile(mut self, profile: HalfDuplexProfile) -> Self {
        if let Some(tx_fifo) = profile.tx_fifo_allowance {
            self.tx_fifo_allowance = tx_fifo;
        }
        self.half_duplex.set_profile(profile);
        self
    }

    /// Active half-duplex timing profile (`doc_based_unqualified`).
    #[cfg(target_os = "linux")]
    pub fn half_duplex_profile(&self) -> &HalfDuplexProfile {
        self.half_duplex.profile()
    }

    /// Current half-duplex recovery state (idle, dirty partial TX, or recovery in progress).
    #[cfg(target_os = "linux")]
    pub fn half_duplex_recovery_state(&self) -> HalfDuplexRecoveryState {
        self.half_duplex.recovery_state()
    }

    /// Zero-allocation counters for half-duplex serial I/O and recovery.
    #[cfg(target_os = "linux")]
    pub fn half_duplex_diagnostics(&self) -> HalfDuplexDiagnostics {
        self.half_duplex.diagnostics()
    }

    /// Instantaneous kernel RX input queue occupancy in bytes (`FIONREAD`), if available.
    #[cfg(target_os = "linux")]
    pub fn rx_inq_bytes(&self) -> Option<usize> {
        raw_inq_bytes_fd(self.raw_fd).ok()
    }

    /// Single-attempt nonblocking RX primitive for `FashionStarArmDriver::with_bounded_serial_io`.
    ///
    /// Returns `Ok(0)` when the kernel RX queue is empty (`EAGAIN`). EOF/hangup and OS errors
    /// return `Err` and are never disguised as an empty queue.
    #[cfg(target_os = "linux")]
    pub fn half_duplex_read(&mut self, buf: &mut [u8]) -> Result<usize, TransportError> {
        let mut ops = LinuxHalfDuplexOps {
            raw_fd: self.raw_fd,
            nonblocking_active: &mut self.nonblocking_active,
            baud_rate: self.config.baud_rate,
            tx_fifo_allowance: self.tx_fifo_allowance,
        };
        self.half_duplex.read(&mut ops, buf)
    }

    /// Single-attempt nonblocking half-duplex TX primitive for
    /// `FashionStarArmDriver::with_bounded_serial_io`.
    ///
    /// Enforces clean TX state, empty kernel TX queue (`TIOCOUTQ == 0`), wire + adapter FIFO
    /// pacing, and previous reply completion/window before submitting. Fails closed on partial I/O
    /// by latching destructive recovery.
    #[cfg(target_os = "linux")]
    pub fn half_duplex_write(&mut self, packet: &[u8]) -> Result<usize, TransportError> {
        let mut ops = LinuxHalfDuplexOps {
            raw_fd: self.raw_fd,
            nonblocking_active: &mut self.nonblocking_active,
            baud_rate: self.config.baud_rate,
            tx_fifo_allowance: self.tx_fifo_allowance,
        };
        self.half_duplex.write(&mut ops, packet)
    }

    /// Nonblocking half-duplex recovery primitive (adapter FIFO + device parser) for
    /// `FashionStarArmDriver::with_bounded_serial_io`.
    ///
    /// Performs destructive `TCIOFLUSH` + quiet-window recovery after partial TX / TX errors, and
    /// non-destructive RX/wire fencing (preserving valid TX framing and torque state) on clean
    /// lines.
    #[cfg(target_os = "linux")]
    pub fn half_duplex_recover(&mut self) -> Result<bool, TransportError> {
        let mut ops = LinuxHalfDuplexOps {
            raw_fd: self.raw_fd,
            nonblocking_active: &mut self.nonblocking_active,
            baud_rate: self.config.baud_rate,
            tx_fifo_allowance: self.tx_fifo_allowance,
        };
        self.half_duplex.recover(&mut ops)
    }

    #[cfg(target_os = "linux")]
    fn ensure_nonblocking(&mut self, enable: bool) -> Result<(), BoundedIoError> {
        ensure_nonblocking_fd(self.raw_fd, &mut self.nonblocking_active, enable)
    }

    #[cfg(target_os = "linux")]
    fn raw_outq_bytes(&self) -> Result<usize, BoundedIoError> {
        raw_outq_bytes_fd(self.raw_fd)
    }
}

#[cfg(target_os = "linux")]
fn ensure_nonblocking_fd(
    raw_fd: std::os::unix::io::RawFd,
    nonblocking_active: &mut bool,
    enable: bool,
) -> Result<(), BoundedIoError> {
    if *nonblocking_active == enable {
        return Ok(());
    }
    // SAFETY: `raw_fd` is owned by the live `SerialTransport` for the duration of the call.
    let flags = unsafe { libc::fcntl(raw_fd, libc::F_GETFL) };
    if flags < 0 {
        return Err(BoundedIoError::OsError(raw_last_errno()));
    }
    let desired = if enable {
        flags | libc::O_NONBLOCK
    } else {
        flags & !libc::O_NONBLOCK
    };
    if desired != flags {
        // SAFETY: valid open fd and `F_SETFL` integer flags.
        let rc = unsafe { libc::fcntl(raw_fd, libc::F_SETFL, desired) };
        if rc < 0 {
            return Err(BoundedIoError::OsError(raw_last_errno()));
        }
    }
    *nonblocking_active = enable;
    Ok(())
}

#[cfg(target_os = "linux")]
fn raw_outq_bytes_fd(raw_fd: std::os::unix::io::RawFd) -> Result<usize, BoundedIoError> {
    let mut outq: libc::c_int = 0;
    // SAFETY: valid open TTY/PTY fd; `TIOCOUTQ` writes one `c_int`.
    let rc = unsafe { libc::ioctl(raw_fd, libc::TIOCOUTQ as _, &mut outq) };
    if rc < 0 {
        return Err(BoundedIoError::OsError(raw_last_errno()));
    }
    Ok(outq.max(0) as usize)
}

#[cfg(target_os = "linux")]
fn raw_inq_bytes_fd(raw_fd: std::os::unix::io::RawFd) -> Result<usize, BoundedIoError> {
    let mut inq: libc::c_int = 0;
    // SAFETY: valid open TTY/PTY fd; `FIONREAD` writes one `c_int`.
    let rc = unsafe { libc::ioctl(raw_fd, libc::FIONREAD as _, &mut inq) };
    if rc < 0 {
        return Err(BoundedIoError::OsError(raw_last_errno()));
    }
    Ok(inq.max(0) as usize)
}

#[cfg(target_os = "linux")]
fn raw_tcflush_fd(
    raw_fd: std::os::unix::io::RawFd,
    queue_selector: libc::c_int,
) -> Result<(), BoundedIoError> {
    const MAX_EINTR_RETRIES: u8 = 4;
    for _ in 0..MAX_EINTR_RETRIES {
        // SAFETY: `raw_fd` is owned by the live `SerialTransport`.
        if unsafe { libc::tcflush(raw_fd, queue_selector) } == 0 {
            return Ok(());
        }
        let err = raw_last_errno();
        if err == libc::EINTR {
            continue;
        }
        return Err(BoundedIoError::OsError(err));
    }
    Err(BoundedIoError::OsError(libc::EINTR))
}

#[cfg(target_os = "linux")]
fn raw_read_nonblocking_fd(
    raw_fd: std::os::unix::io::RawFd,
    nonblocking_active: &mut bool,
    buf: &mut [u8],
) -> Result<usize, BoundedIoError> {
    if buf.is_empty() {
        return Ok(0);
    }
    ensure_nonblocking_fd(raw_fd, nonblocking_active, true)?;
    const MAX_EINTR_RETRIES: u8 = 4;
    for _ in 0..MAX_EINTR_RETRIES {
        // SAFETY: `raw_fd` is valid, `O_NONBLOCK` is set, and `buf` is writable.
        let rc = unsafe { libc::read(raw_fd, buf.as_mut_ptr().cast(), buf.len()) };
        if rc > 0 {
            return Ok(rc as usize);
        }
        if rc == 0 {
            return Err(BoundedIoError::OsError(libc::EIO));
        }
        let err = raw_last_errno();
        if err == libc::EINTR {
            continue;
        }
        if err == libc::EAGAIN || err == libc::EWOULDBLOCK {
            return Ok(0);
        }
        return Err(BoundedIoError::OsError(err));
    }
    Err(BoundedIoError::OsError(libc::EINTR))
}

#[cfg(target_os = "linux")]
fn raw_write_nonblocking_fd(
    raw_fd: std::os::unix::io::RawFd,
    nonblocking_active: &mut bool,
    buf: &[u8],
) -> Result<usize, TransportError> {
    if buf.is_empty() {
        return Ok(0);
    }
    ensure_nonblocking_fd(raw_fd, nonblocking_active, true)?;
    const MAX_EINTR_RETRIES: u8 = 4;
    for _ in 0..MAX_EINTR_RETRIES {
        // SAFETY: `raw_fd` is valid, `O_NONBLOCK` is set, and `buf` is readable for `buf.len()`.
        let rc = unsafe { libc::write(raw_fd, buf.as_ptr().cast(), buf.len()) };
        if rc >= 0 {
            return Ok(rc as usize);
        }
        let err = raw_last_errno();
        if err == libc::EINTR {
            continue;
        }
        if err == libc::EAGAIN || err == libc::EWOULDBLOCK {
            return Err(TransportError::WouldBlock);
        }
        if err == libc::ENOBUFS {
            return Err(TransportError::NoBufferSpace);
        }
        return Err(TransportError::Io(std::io::Error::from_raw_os_error(err)));
    }
    Err(TransportError::WouldBlock)
}

#[cfg(target_os = "linux")]
struct LinuxHalfDuplexOps<'a> {
    raw_fd: std::os::unix::io::RawFd,
    nonblocking_active: &'a mut bool,
    baud_rate: u32,
    tx_fifo_allowance: Duration,
}

#[cfg(target_os = "linux")]
impl HalfDuplexOps for LinuxHalfDuplexOps<'_> {
    fn now(&self) -> Instant {
        Instant::now()
    }

    fn baud_rate(&self) -> u32 {
        self.baud_rate
    }

    fn base_tx_fifo_allowance(&self) -> Duration {
        self.tx_fifo_allowance
    }

    fn tx_outq_bytes(&self) -> Result<usize, TransportError> {
        raw_outq_bytes_fd(self.raw_fd).map_err(TransportError::from)
    }

    fn rx_inq_bytes(&self) -> Result<usize, TransportError> {
        raw_inq_bytes_fd(self.raw_fd).map_err(TransportError::from)
    }

    fn read_nonblocking(&mut self, buf: &mut [u8]) -> Result<usize, TransportError> {
        raw_read_nonblocking_fd(self.raw_fd, self.nonblocking_active, buf)
            .map_err(TransportError::from)
    }

    fn write_nonblocking(&mut self, buf: &[u8]) -> Result<usize, TransportError> {
        raw_write_nonblocking_fd(self.raw_fd, self.nonblocking_active, buf)
    }

    fn flush_input(&mut self) -> Result<(), TransportError> {
        raw_tcflush_fd(self.raw_fd, libc::TCIFLUSH).map_err(TransportError::from)
    }

    fn flush_both(&mut self) -> Result<(), TransportError> {
        raw_tcflush_fd(self.raw_fd, libc::TCIOFLUSH).map_err(TransportError::from)
    }
}

impl Transport for SerialTransport {
    #[cfg(target_os = "linux")]
    fn supports_bounded_io(&self) -> bool {
        true
    }

    fn tx_wire_budget(&self, len: usize) -> Duration {
        serial_wire_time(len, self.config.baud_rate).saturating_add(self.tx_fifo_allowance)
    }

    fn tx_wire_min_time(&self, len: usize) -> Duration {
        serial_wire_time(len, self.config.baud_rate)
    }

    #[cfg(target_os = "linux")]
    fn tx_outq_bytes(&self) -> Option<usize> {
        self.raw_outq_bytes().ok()
    }

    #[cfg(target_os = "linux")]
    fn write_bounded_fenced(
        &mut self,
        buf: &[u8],
        deadline: Instant,
        pre_write_check: &mut dyn FnMut() -> bool,
    ) -> Result<(), BoundedIoError> {
        if buf.is_empty() {
            return Ok(());
        }
        let needed = self.tx_wire_budget(buf.len());
        let now = Instant::now();
        if now >= deadline || deadline.saturating_duration_since(now) < needed {
            return Err(BoundedIoError::BudgetExhausted);
        }
        self.ensure_nonblocking(true)?;
        loop {
            if self.raw_outq_bytes()? != 0 {
                return Err(BoundedIoError::QueueNotEmpty);
            }
            let now = Instant::now();
            if now >= deadline || deadline.saturating_duration_since(now) < needed {
                return Err(BoundedIoError::BudgetExhausted);
            }
            if !pre_write_check() {
                return Err(BoundedIoError::Fenced);
            }
            if deadline.saturating_duration_since(Instant::now()) < needed {
                return Err(BoundedIoError::BudgetExhausted);
            }
            // SAFETY: `self.raw_fd` is valid, `O_NONBLOCK` is set, and `buf` is readable for `buf.len()`.
            let rc = unsafe { libc::write(self.raw_fd, buf.as_ptr().cast(), buf.len()) };
            if rc < 0 {
                let err = raw_last_errno();
                if err == libc::EINTR {
                    continue;
                }
                if err == libc::EAGAIN || err == libc::EWOULDBLOCK {
                    return Err(BoundedIoError::QueueNotEmpty);
                }
                return Err(BoundedIoError::OsError(err));
            }
            let written = rc as usize;
            if written == 0 {
                return Err(BoundedIoError::WriteZero);
            }
            if written < buf.len() {
                return Err(BoundedIoError::ShortWrite { written });
            }
            return Ok(());
        }
    }

    #[cfg(target_os = "linux")]
    fn read_bounded(&mut self, buf: &mut [u8], deadline: Instant) -> Result<usize, BoundedIoError> {
        self.read_bounded_fenced(buf, deadline, &mut || true)
    }

    #[cfg(target_os = "linux")]
    fn read_bounded_fenced(
        &mut self,
        buf: &mut [u8],
        deadline: Instant,
        pre_read_check: &mut dyn FnMut() -> bool,
    ) -> Result<usize, BoundedIoError> {
        if buf.is_empty() {
            return Ok(0);
        }
        self.ensure_nonblocking(true)?;
        loop {
            let now = Instant::now();
            if now >= deadline {
                return Ok(0);
            }
            if !pre_read_check() {
                return Err(BoundedIoError::Fenced);
            }
            if Instant::now() >= deadline {
                return Ok(0);
            }
            // SAFETY: `self.raw_fd` is valid, `O_NONBLOCK` is set, and `buf` is writable for `buf.len()`.
            let rc = unsafe { libc::read(self.raw_fd, buf.as_mut_ptr().cast(), buf.len()) };
            if rc > 0 {
                return Ok(rc as usize);
            }
            if rc == 0 {
                return Err(BoundedIoError::OsError(libc::EIO));
            }
            let err = raw_last_errno();
            if err == libc::EINTR {
                continue;
            }
            if err != libc::EAGAIN && err != libc::EWOULDBLOCK {
                return Err(BoundedIoError::OsError(err));
            }
            if !pre_read_check() {
                return Err(BoundedIoError::Fenced);
            }
            let rem = deadline.saturating_duration_since(Instant::now());
            if rem.is_zero() {
                return Ok(0);
            }
            let ts = libc::timespec {
                tv_sec: rem.as_secs().min(i64::MAX as u64) as _,
                tv_nsec: rem.subsec_nanos() as libc::c_long,
            };
            let mut pfd = libc::pollfd {
                fd: self.raw_fd,
                events: libc::POLLIN,
                revents: 0,
            };
            // SAFETY: valid `pollfd` array of length 1 and valid `timespec`; null sigmask leaves signal mask unchanged.
            let prc = unsafe { libc::ppoll(&mut pfd, 1, &ts, std::ptr::null()) };
            if prc < 0 {
                let pe = raw_last_errno();
                if pe == libc::EINTR {
                    continue;
                }
                return Err(BoundedIoError::OsError(pe));
            }
            if prc == 0 {
                return Ok(0);
            }
            if (pfd.revents & libc::POLLIN) == 0
                && (pfd.revents & (libc::POLLERR | libc::POLLHUP | libc::POLLNVAL)) != 0
            {
                return Err(BoundedIoError::OsError(libc::EIO));
            }
        }
    }

    #[cfg(target_os = "linux")]
    fn try_read_nonblocking(&mut self, buf: &mut [u8]) -> Result<usize, BoundedIoError> {
        raw_read_nonblocking_fd(self.raw_fd, &mut self.nonblocking_active, buf)
    }

    #[cfg(target_os = "linux")]
    fn clear_input_nonblocking(&mut self) -> Result<(), BoundedIoError> {
        raw_tcflush_fd(self.raw_fd, libc::TCIFLUSH)
    }

    fn read(&mut self, buf: &mut [u8]) -> Result<usize, TransportError> {
        #[cfg(target_os = "linux")]
        self.ensure_nonblocking(false)?;
        match self.port.read(buf) {
            Ok(n) => Ok(n),
            Err(e) if e.kind() == std::io::ErrorKind::TimedOut => Ok(0),
            Err(e) => Err(TransportError::Io(e)),
        }
    }

    fn write(&mut self, buf: &[u8]) -> Result<usize, TransportError> {
        #[cfg(target_os = "linux")]
        self.ensure_nonblocking(false)?;
        self.port.write(buf).map_err(TransportError::Io)
    }

    fn flush(&mut self) -> Result<(), TransportError> {
        #[cfg(target_os = "linux")]
        self.ensure_nonblocking(false)?;
        self.port.flush().map_err(TransportError::Io)
    }

    fn clear_input_buffer(&mut self) {
        let _ = self.port.clear(serialport::ClearBuffer::Input);
    }
}

impl AsyncTransport for SerialTransport {
    async fn read_async(&mut self, buf: &mut [u8]) -> Result<usize, TransportError> {
        self.read(buf)
    }

    async fn write_async(&mut self, buf: &[u8]) -> Result<usize, TransportError> {
        self.write(buf)
    }

    async fn flush_async(&mut self) -> Result<(), TransportError> {
        self.flush()
    }
}
