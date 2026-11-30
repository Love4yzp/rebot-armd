use feetech_bench::codec;
use std::fs::{self, File, OpenOptions};
use std::io::{self, Read, Write};
use std::mem::MaybeUninit;
use std::os::fd::AsRawFd;
use std::os::unix::fs::OpenOptionsExt;
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::{Duration, Instant};

const DEVICE: &str = "/dev/ttySC0";
const IO_TIMEOUT: Duration = Duration::from_millis(100);
static STOP: AtomicBool = AtomicBool::new(false);

extern "C" fn stop(_: libc::c_int) {
    STOP.store(true, Ordering::Relaxed);
}

pub fn install_handlers() -> io::Result<()> {
    let mut action: libc::sigaction = unsafe { std::mem::zeroed() };
    action.sa_sigaction = stop as *const () as libc::sighandler_t;
    unsafe {
        check(libc::sigemptyset(&mut action.sa_mask))?;
        for signal in [libc::SIGINT, libc::SIGTERM] {
            check(libc::sigaction(signal, &action, std::ptr::null_mut()))?;
        }
    }
    Ok(())
}

pub fn cancelled() -> io::Result<()> {
    if STOP.load(Ordering::Relaxed) {
        Err(io::Error::new(io::ErrorKind::Interrupted, "interrupted"))
    } else {
        Ok(())
    }
}

fn check(result: libc::c_int) -> io::Result<()> {
    if result < 0 {
        Err(io::Error::last_os_error())
    } else {
        Ok(())
    }
}

fn armd_stopped() -> io::Result<()> {
    for path in ["/run/armd.pid", "/var/run/armd.pid"] {
        if fs::exists(path)? {
            return Err(io::Error::other(format!("armd PID file present at {path}")));
        }
    }
    // Equivalent to checking pidof armd, without relying on a BusyBox applet.
    for entry in fs::read_dir("/proc")? {
        let entry = entry?;
        if entry
            .file_name()
            .to_str()
            .is_some_and(|s| s.parse::<u32>().is_ok())
        {
            match fs::read(entry.path().join("comm")) {
                Ok(name) if name == b"armd\n" => return Err(io::Error::other("armd is running")),
                Ok(_) => (),
                Err(error) if error.kind() == io::ErrorKind::NotFound => (),
                Err(error) => return Err(error),
            }
        }
    }
    Ok(())
}

pub struct Line {
    file: File,
    original: Option<libc::termios>,
    armed: bool,
}

pub struct Exchange {
    pub write_start: Instant,
    pub write_return: Instant,
    pub outq_zero: Option<Instant>,
    pub rx: Vec<u8>,
    pub received: Vec<Instant>,
    /// One entry per userspace read() that returned data: completion time and byte count.
    pub chunks: Vec<(Instant, usize)>,
    pub initial_outq: libc::c_int,
    pub echo_bytes: usize,
    pub torque_trip: Option<u8>,
}

impl Line {
    pub fn open() -> io::Result<Self> {
        cancelled()?;
        armd_stopped()?;
        let file = OpenOptions::new()
            .read(true)
            .write(true)
            .custom_flags(libc::O_NOCTTY | libc::O_NONBLOCK | libc::O_CLOEXEC)
            .open(DEVICE)?;
        let fd = file.as_raw_fd();
        let mut original = MaybeUninit::uninit();
        unsafe {
            check(libc::flock(fd, libc::LOCK_EX | libc::LOCK_NB))?;
            check(libc::tcgetattr(fd, original.as_mut_ptr()))?;
            check(libc::ioctl(fd, libc::TIOCEXCL))?;
        }
        let original = unsafe { original.assume_init() };
        let mut line = Self {
            file,
            original: None,
            armed: false,
        };
        armd_stopped()?;
        let mut raw = original;
        unsafe {
            libc::cfmakeraw(&mut raw);
            raw.c_cflag &= !(libc::CSTOPB | libc::CRTSCTS);
            raw.c_cflag |= libc::CLOCAL | libc::CREAD;
            check(libc::cfsetispeed(&mut raw, libc::B1000000))?;
            check(libc::cfsetospeed(&mut raw, libc::B1000000))?;
            check(libc::tcsetattr(fd, libc::TCSANOW, &raw))?;
        }
        line.original = Some(original);
        line.armed = true;
        unsafe {
            check(libc::tcflush(fd, libc::TCIFLUSH))?;
        }
        Ok(line)
    }

    pub fn outq(&self) -> io::Result<libc::c_int> {
        let mut queued: libc::c_int = 0;
        unsafe {
            check(libc::ioctl(
                self.file.as_raw_fd(),
                libc::TIOCOUTQ,
                &mut queued,
            ))?;
        }
        Ok(queued)
    }

    fn send(&mut self, mut bytes: &[u8], cleanup: bool) -> io::Result<(Instant, Instant)> {
        if !cleanup {
            cancelled()?;
        }
        let start = Instant::now();
        while !bytes.is_empty() {
            if start.elapsed() >= IO_TIMEOUT {
                return Err(io::Error::new(
                    io::ErrorKind::TimedOut,
                    "serial write timeout",
                ));
            }
            match self.file.write(bytes) {
                Ok(n) if n > 0 => bytes = &bytes[n..],
                Ok(_) => return Err(io::ErrorKind::WriteZero.into()),
                Err(error) if error.kind() == io::ErrorKind::WouldBlock => {
                    std::thread::sleep(Duration::from_micros(50));
                }
                Err(error) if error.kind() == io::ErrorKind::Interrupted => (),
                Err(error) => return Err(error),
            }
        }
        Ok((start, Instant::now()))
    }

    pub fn exchange(
        &mut self,
        tx: &[u8],
        seed: &[u8],
        window: Duration,
        cleanup: bool,
    ) -> io::Result<Exchange> {
        if !seed.is_empty() {
            self.send(seed, cleanup)?;
        }
        let initial_outq = self.outq()?;
        let (write_start, write_return) = self.send(tx, cleanup)?;
        let deadline = write_return + window;
        let mut exchange = Exchange {
            write_start,
            write_return,
            outq_zero: None,
            rx: Vec::new(),
            received: Vec::new(),
            chunks: Vec::new(),
            initial_outq,
            echo_bytes: 0,
            torque_trip: None,
        };
        let torque_targets = match tx {
            [0xff, 0xff, id, 4, codec::READ, codec::TORQUE, _, _] => std::slice::from_ref(id),
            [0xff, 0xff, codec::BROADCAST, _, codec::SYNC_READ, codec::TORQUE, _, ids @ .., _] => {
                ids
            }
            _ => &[],
        };
        let mut buf = [0; 256];
        while Instant::now() < deadline {
            if !cleanup {
                cancelled()?;
            }
            if exchange.outq_zero.is_none() && self.outq()? == 0 {
                exchange.outq_zero = Some(Instant::now());
            }
            match self.file.read(&mut buf) {
                Ok(0) => std::thread::sleep(Duration::from_micros(50)),
                Ok(n) => {
                    let stamp = Instant::now();
                    exchange.rx.extend_from_slice(&buf[..n]);
                    exchange.chunks.push((stamp, n));
                    exchange.received.resize(exchange.rx.len(), stamp);
                    if !torque_targets.is_empty() {
                        let rx = codec::strip_echo(&exchange.rx, tx);
                        if let Some(frame) = codec::statuses(rx).iter().find(|frame| {
                            torque_targets.contains(&frame.id)
                                && frame.checksum_ok
                                && frame.payload.first().is_some_and(|&value| value != 0)
                        }) {
                            exchange.torque_trip = Some(frame.id);
                            self.torque_off()?;
                            break;
                        }
                    }
                }
                Err(error) if error.kind() == io::ErrorKind::WouldBlock => {
                    std::thread::sleep(Duration::from_micros(50));
                }
                Err(error) if error.kind() == io::ErrorKind::Interrupted => (),
                Err(error) => return Err(error),
            }
        }
        let after_seed = codec::strip_echo(&exchange.rx, seed);
        exchange.echo_bytes = exchange.rx.len() - codec::strip_echo(after_seed, tx).len();
        Ok(exchange)
    }

    pub fn torque_off(&mut self) -> io::Result<()> {
        let (_, sent) = self.send(&codec::torque_off(&crate::IDS), true)?;
        while self.outq()? != 0 {
            if sent.elapsed() >= IO_TIMEOUT {
                return Err(io::Error::new(
                    io::ErrorKind::TimedOut,
                    "torque-off drain timeout",
                ));
            }
            std::thread::sleep(Duration::from_micros(50));
        }
        // The bridge may still have up to 64 bytes after the kernel queue empties.
        std::thread::sleep(Duration::from_millis(2));
        Ok(())
    }

    pub fn finish(&mut self) {
        self.armed = false;
    }
}

impl Drop for Line {
    fn drop(&mut self) {
        if self.armed {
            if let Err(error) = self.torque_off() {
                eprintln!("broadcast torque-off failed: {error}");
            }
        }
        if let Some(original) = self.original {
            unsafe {
                libc::tcsetattr(self.file.as_raw_fd(), libc::TCSANOW, &original);
            }
        }
        unsafe {
            libc::ioctl(self.file.as_raw_fd(), libc::TIOCNXCL);
        }
        // Closing releases flock.
    }
}
