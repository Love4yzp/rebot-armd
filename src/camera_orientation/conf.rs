//! `camera.conf`: parser with the semantics of the reCamera VI loader
//! (`components/sophgo/video/src/camera_conf.c` `app_ipcam_CameraConf_Load`, which decides the
//! image) and an atomic canonical writer that keeps every other line.

use std::io::Write;
use std::path::Path;

/// camera.conf values. Defaults (missing file, bad lines): all 0.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Bits {
    pub mirror: bool,
    pub flip: bool,
    /// 0 or 180.
    pub rotation: u16,
}

impl Bits {
    pub fn effective(self) -> super::Orientation {
        super::Orientation::from_bits(self.mirror, self.flip, self.rotation)
    }

    /// The canonical bits armd writes for a rotation: mirror 0, flip 0.
    pub fn canonical(rotation: u16) -> Self {
        Self { mirror: false, flip: false, rotation }
    }
}

/// `fgets(line, 128, fp)` chunks: at most 127 bytes, ending after a `\n` when one comes first.
fn fgets_chunks(text: &[u8]) -> impl Iterator<Item = &[u8]> {
    let mut rest = text;
    std::iter::from_fn(move || {
        if rest.is_empty() { return None; }
        let max = rest.len().min(127);
        let end = rest[..max].iter().position(|&b| b == b'\n').map_or(max, |i| i + 1);
        let (chunk, tail) = rest.split_at(end);
        rest = tail;
        Some(chunk)
    })
}

/// C `isspace` in the C locale.
fn c_space(b: u8) -> bool { matches!(b, b' ' | b'\t' | b'\n' | 0x0b | 0x0c | b'\r') }

fn c_trim(s: &[u8]) -> &[u8] {
    let start = s.iter().position(|&b| !c_space(b)).unwrap_or(s.len());
    let end = s.iter().rposition(|&b| !c_space(b)).map_or(start, |i| i + 1);
    &s[start..end.max(start)]
}

/// `cc_parse_int`: `strtol(s, &end, 10)` that must consume the whole (trimmed, non-empty) value.
fn c_parse_int(s: &[u8]) -> Option<i128> {
    let body = s.strip_prefix(b"+").or_else(|| s.strip_prefix(b"-")).unwrap_or(s);
    if body.is_empty() || !body.iter().all(u8::is_ascii_digit) { return None; }
    // strtol saturates at LONG_MIN / LONG_MAX; neither is a valid value, so any big number works.
    let mag = std::str::from_utf8(body).ok()?.parse::<i128>().unwrap_or(i128::MAX);
    Some(if s.first() == Some(&b'-') { -mag } else { mag })
}

/// A chunk's `(key, value)` when it is a `KEY=VALUE` line (not blank, not a comment).
fn key_value(chunk: &[u8]) -> Option<(&[u8], &[u8])> {
    // the C loader stops at a NUL byte (strlen)
    let chunk = &chunk[..chunk.iter().position(|&b| b == 0).unwrap_or(chunk.len())];
    let p = c_trim(chunk);
    if p.is_empty() || p[0] == b'#' { return None; }
    let eq = p.iter().position(|&b| b == b'=')?;
    Some((c_trim(&p[..eq]), c_trim(&p[eq + 1..])))
}

/// Parse camera.conf text exactly as the VI loader does: whitelisted keys, the last valid line
/// wins, invalid values and unknown keys are ignored.
pub fn parse(text: &[u8]) -> Bits {
    let mut bits = Bits::default();
    for chunk in fgets_chunks(text) {
        let Some((key, val)) = key_value(chunk) else { continue };
        let Some(v) = c_parse_int(val) else { continue };
        match key {
            b"CAM_MIRROR" if v == 0 || v == 1 => bits.mirror = v == 1,
            b"CAM_FLIP" if v == 0 || v == 1 => bits.flip = v == 1,
            b"CAM_ROTATION" if v == 0 || v == 180 => bits.rotation = v as u16,
            _ => {}
        }
    }
    bits
}

/// Read and parse `path`; a missing file is all defaults. `Ok((bits, raw))`, raw = None when
/// the file does not exist.
pub fn load(path: &Path) -> std::io::Result<(Bits, Option<Vec<u8>>)> {
    match std::fs::read(path) {
        Ok(raw) => Ok((parse(&raw), Some(raw))),
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => Ok((Bits::default(), None)),
        Err(e) => Err(e),
    }
}

const KEYS: [&str; 3] = ["CAM_MIRROR", "CAM_FLIP", "CAM_ROTATION"];

fn value_of(bits: Bits, key: &str) -> String {
    match key {
        "CAM_MIRROR" => u8::from(bits.mirror).to_string(),
        "CAM_FLIP" => u8::from(bits.flip).to_string(),
        _ => bits.rotation.to_string(),
    }
}

/// `existing` with the three keys set to `bits`: whole-line key lines are dropped and the three
/// canonical lines appended at the end, every other line (comments, unknown keys, long lines) is
/// kept byte for byte. The VI loader takes the last valid line, so [`parse`] of the result is
/// `bits` whatever the kept lines hold.
pub fn render(existing: Option<&[u8]>, bits: Bits) -> Vec<u8> {
    let mut out: Vec<u8> = Vec::new();
    match existing {
        Some(text) => {
            for line in text.split_inclusive(|&b| b == b'\n') {
                let is_key = line.len() <= 127
                    && key_value(line).is_some_and(|(k, _)| KEYS.iter().any(|key| key.as_bytes() == k));
                if is_key { continue; }
                out.extend_from_slice(line);
                if !line.ends_with(b"\n") { out.push(b'\n'); }
            }
        }
        None => out.extend_from_slice(b"# Camera picture orientation (written by armd; same file as the reCamera console)\n"),
    }
    for key in KEYS {
        out.extend_from_slice(format!("{key}={}\n", value_of(bits, key)).as_bytes());
    }
    out
}

/// Why [`write_atomic`] failed.
#[derive(Debug)]
pub enum WriteError {
    /// Nothing was renamed: the old file is unchanged.
    NotCommitted(std::io::Error),
    /// The new file was renamed into place but the directory sync failed: on disk now, durability
    /// across a power cut unknown.
    DurabilityUnknown(std::io::Error),
}

impl std::fmt::Display for WriteError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::NotCommitted(e) => write!(f, "{e}"),
            Self::DurabilityUnknown(e) => write!(f, "renamed, directory sync failed: {e}"),
        }
    }
}

/// Directory fsync (the last step of [`write_atomic`]); replaceable in tests.
pub type DirSync = fn(&Path) -> std::io::Result<()>;

pub fn sync_dir(dir: &Path) -> std::io::Result<()> { std::fs::File::open(dir)?.sync_all() }

/// Write `text` to `path` atomically: `<path>.tmp.<pid>` in the same directory (mode 0644),
/// fsync, rename over `path`, then `dir_sync` of the directory. Before the rename a failure
/// leaves the old file and removes the temporary one.
pub fn write_atomic_with(path: &Path, text: &[u8], dir_sync: DirSync) -> Result<(), WriteError> {
    let dir = path.parent().filter(|d| !d.as_os_str().is_empty()).unwrap_or(Path::new("."));
    let name = path.file_name().ok_or_else(|| WriteError::NotCommitted(std::io::Error::other("camera.conf path has no file name")))?;
    let tmp = dir.join(format!("{}.tmp.{}", name.to_string_lossy(), std::process::id()));
    let res = (|| {
        let mut opts = std::fs::OpenOptions::new();
        opts.write(true).create(true).truncate(true);
        #[cfg(unix)]
        std::os::unix::fs::OpenOptionsExt::mode(&mut opts, 0o644);
        let mut f = opts.open(&tmp)?;
        f.write_all(text)?;
        f.sync_all()?;
        drop(f);
        std::fs::rename(&tmp, path)
    })();
    if let Err(e) = res {
        let _ = std::fs::remove_file(&tmp);
        return Err(WriteError::NotCommitted(e));
    }
    dir_sync(dir).map_err(WriteError::DurabilityUnknown)
}

/// [`write_atomic_with`] with the real directory fsync.
pub fn write_atomic(path: &Path, text: &[u8]) -> Result<(), WriteError> { write_atomic_with(path, text, sync_dir) }

/// Exclusive `flock` on `<camera.conf>.lock`, held by every commit (armd's service and the
/// `camera-conf` CLI of the init script); released when dropped.
pub struct ConfLock {
    _file: std::fs::File,
}

pub fn lock(path: &Path) -> std::io::Result<ConfLock> {
    let mut name = path.as_os_str().to_owned();
    name.push(".lock");
    let f = std::fs::OpenOptions::new().create(true).truncate(false).write(true).open(std::path::PathBuf::from(name))?;
    #[cfg(unix)]
    {
        use std::os::fd::AsRawFd;
        // SAFETY: flock on an fd owned by `f` for its lifetime.
        if unsafe { libc::flock(f.as_raw_fd(), libc::LOCK_EX) } != 0 {
            return Err(std::io::Error::last_os_error());
        }
    }
    Ok(ConfLock { _file: f })
}

/// Set the rotation canonically (mirror 0, flip 0) in `path`, keeping other lines. Returns the
/// written bytes. Used by armd's API and by `armd camera-conf set-rotation` (console settings).
pub fn set_rotation(path: &Path, rotation: u16) -> std::io::Result<Vec<u8>> {
    if rotation != 0 && rotation != 180 {
        return Err(std::io::Error::new(std::io::ErrorKind::InvalidInput, "rotation must be 0 or 180"));
    }
    let _lock = lock(path)?;
    let existing = match std::fs::read(path) {
        Ok(raw) => Some(raw),
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => None,
        Err(e) => return Err(e),
    };
    let text = render(existing.as_deref(), Bits::canonical(rotation));
    write_atomic(path, &text).map_err(|e| match e {
        WriteError::NotCommitted(e) | WriteError::DurabilityUnknown(e) => e,
    })?;
    Ok(text)
}

/// `armd camera-conf <get|set-rotation 0|180> [--path <file>]`: the shared writer for the init
/// script (console setting `camera.rotation`). Exit code 0 on success.
pub fn cli_main(args: &[String]) -> i32 {
    let mut path = std::env::var_os("ARMD_CAMERA_CONF")
        .map_or_else(|| std::path::PathBuf::from(super::DEFAULT_CONF_PATH), std::path::PathBuf::from);
    let mut rest: Vec<&str> = Vec::new();
    let mut it = args.iter();
    while let Some(a) = it.next() {
        if a == "--path" {
            match it.next() {
                Some(p) => path = p.into(),
                None => { eprintln!("--path needs a file"); return 2; }
            }
        } else {
            rest.push(a);
        }
    }
    match rest.as_slice() {
        ["get"] => match load(&path) {
            Ok((b, _)) => {
                println!("mirror={} flip={} rotation={} effective={}", u8::from(b.mirror), u8::from(b.flip), b.rotation, b.effective().name());
                0
            }
            Err(e) => { eprintln!("cannot read {}: {e}", path.display()); 1 }
        },
        ["set-rotation", r] => match r.parse::<u16>().ok().filter(|r| *r == 0 || *r == 180) {
            Some(r) => match set_rotation(&path, r) {
                Ok(_) => 0,
                Err(e) => { eprintln!("cannot write {}: {e}", path.display()); 1 }
            },
            None => { eprintln!("rotation must be 0 or 180"); 2 }
        },
        _ => {
            eprintln!("usage: armd camera-conf get | set-rotation <0|180> [--path <camera.conf>]");
            2
        }
    }
}
