//! Binary PGM (`P5`, maxval 255) encoding and parsing for `measure_multiview` debug bundles.

use crate::mview_stereo::Gray;

/// Validate exact integer pixel dimensions from a camera model `[w, h]` (no rounding of
/// fractional sizes).
pub(crate) fn exact_camera_dims(size: [f64; 2], label: &str) -> Result<(usize, usize), String> {
    let [w, h] = size;
    if !w.is_finite()
        || !h.is_finite()
        || w <= 0.0
        || h <= 0.0
        || w.fract() != 0.0
        || h.fract() != 0.0
        || w > usize::MAX as f64
        || h > usize::MAX as f64
    {
        return Err(format!("{label} must be positive integer pixels, got {w}x{h}"));
    }
    Ok((w as usize, h as usize))
}

/// Stream a grayscale image directly as canonical binary PGM (`P5\n<w> <h>\n255\n` + exact `w * h`
/// bytes) without allocating an extra copy of the pixel buffer.
pub fn write_pgm<W: std::io::Write>(mut out: W, img: &Gray) -> std::io::Result<()> {
    write!(out, "P5\n{} {}\n255\n", img.w, img.h)?;
    out.write_all(&img.px)
}

/// Encode a grayscale image as canonical binary PGM (`P5\n<w> <h>\n255\n` + exact `w * h` bytes).
pub fn encode_pgm(img: &Gray) -> Vec<u8> {
    let mut out = Vec::with_capacity(32 + img.px.len());
    let _ = write_pgm(&mut out, img);
    out
}

/// Parse a binary PGM (`P5`, maxval 255) into a [`Gray`] matching `expected_size` exactly (no
/// letterbox crop). Consumes **exactly one** ASCII whitespace byte after the maxval token so a
/// first pixel equal to whitespace (`0x20`, `0x0A`, `0x09`, `0x0D`) or `#` (`0x23`) survives.
pub fn parse_pgm(data: &[u8], expected_size: [f64; 2]) -> Result<Gray, String> {
    let mut pos = 0usize;
    let skip_ws_and_comments = |pos: &mut usize| -> Result<(), String> {
        loop {
            while *pos < data.len() && matches!(data[*pos], b' ' | b'\t' | b'\r' | b'\n') {
                *pos += 1;
            }
            if *pos < data.len() && data[*pos] == b'#' {
                while *pos < data.len() && data[*pos] != b'\n' {
                    *pos += 1;
                }
                if *pos < data.len() {
                    *pos += 1;
                } else {
                    return Err("PGM header truncated inside comment".into());
                }
            } else {
                return Ok(());
            }
        }
    };
    let next_token = |pos: &mut usize| -> Result<&[u8], String> {
        skip_ws_and_comments(pos)?;
        let start = *pos;
        while *pos < data.len() && !matches!(data[*pos], b' ' | b'\t' | b'\r' | b'\n' | b'#') {
            *pos += 1;
        }
        if *pos == start {
            return Err("PGM header missing token".into());
        }
        Ok(&data[start..*pos])
    };

    let magic = next_token(&mut pos)?;
    if magic != b"P5" {
        return Err("PGM magic must be P5".into());
    }
    let parse_dim = |tok: &[u8], what: &str| -> Result<usize, String> {
        let s = std::str::from_utf8(tok).map_err(|_| format!("PGM {what} is not ASCII"))?;
        s.parse::<usize>().map_err(|_| format!("PGM invalid {what}: {s}"))
    };
    let w = parse_dim(next_token(&mut pos)?, "width")?;
    let h = parse_dim(next_token(&mut pos)?, "height")?;
    let maxval = parse_dim(next_token(&mut pos)?, "maxval")?;
    if maxval != 255 {
        return Err(format!("PGM maxval must be 255, got {maxval}"));
    }
    if pos >= data.len() || !matches!(data[pos], b' ' | b'\t' | b'\r' | b'\n') {
        return Err("PGM missing single whitespace delimiter after maxval".into());
    }
    pos += 1;

    let (cw, ch) = exact_camera_dims(expected_size, "camera model (intrinsics size)")?;
    if w == 0 || h == 0 || w != cw || h != ch {
        return Err(format!("PGM is {w}x{h}; the camera model (intrinsics size) is {cw}x{ch}"));
    }
    let expected_bytes = w.checked_mul(h).ok_or_else(|| "PGM dimensions overflow".to_string())?;
    let payload = &data[pos..];
    if payload.len() != expected_bytes {
        return Err(format!("PGM payload length mismatch: expected {expected_bytes} bytes, got {}", payload.len()));
    }
    Gray::new(w, h, payload.to_vec()).ok_or_else(|| "PGM buffer creation failed".to_string())
}
