//! Shared lexical cleaner, `#[cfg(test)]`-aware production corpus builder, and item extractors
//! for the source-level invariant scanners in `runtime::rt_tx_budget` and
//! `test_torque_off_when_stopped`.
//!
//! Threat model: these scanners guard against accidental regressions in ordinary code, not
//! adversarial source; no new parser dependency.

use std::collections::{BTreeMap, BTreeSet};
use std::path::{Path, PathBuf};

/// Recursively collect all `.rs` files under `dir` in sorted order.
pub fn collect_rs_files(dir: &Path, out: &mut Vec<PathBuf>) {
    let mut entries: Vec<_> = std::fs::read_dir(dir)
        .unwrap_or_else(|e| panic!("read_dir {}: {e}", dir.display()))
        .map(|e| e.expect("dir entry").path())
        .collect();
    entries.sort();
    for path in entries {
        if path.is_dir() {
            collect_rs_files(&path, out);
        } else if path.extension().and_then(|s| s.to_str()) == Some("rs") {
            out.push(path);
        }
    }
}

/// Blank Rust `//` line comments, nested `/* ... */` block comments, regular/byte/raw string
/// literal interiors, and char/byte literal interiors with ASCII spaces while preserving exact
/// byte offsets, quote delimiters, and `\n` newlines (`out.len() == src.len()`).
pub fn blank_rust_comments_and_literals(src: &str) -> String {
    let bytes = src.as_bytes();
    let len = bytes.len();
    let mut out = String::with_capacity(len);
    let mut i = 0usize;
    while i < len {
        // Line comment: // ... (preserve trailing \n)
        if bytes[i] == b'/' && bytes.get(i + 1) == Some(&b'/') {
            while i < len && bytes[i] != b'\n' {
                out.push(' ');
                i += 1;
            }
            continue;
        }
        // Nested block comment: /* ... */
        if bytes[i] == b'/' && bytes.get(i + 1) == Some(&b'*') {
            let mut depth = 1usize;
            out.push_str("  ");
            i += 2;
            while i < len && depth > 0 {
                if bytes[i] == b'/' && bytes.get(i + 1) == Some(&b'*') {
                    depth += 1;
                    out.push_str("  ");
                    i += 2;
                } else if bytes[i] == b'*' && bytes.get(i + 1) == Some(&b'/') {
                    depth -= 1;
                    out.push_str("  ");
                    i += 2;
                } else {
                    out.push(if bytes[i] == b'\n' { '\n' } else { ' ' });
                    i += 1;
                }
            }
            continue;
        }
        // Raw string literal: r"...", r#"..."#, br#"..."#, cr#"..."#
        let raw_prefix = if matches!(bytes[i], b'b' | b'c')
            && bytes.get(i + 1) == Some(&b'r')
            && !i
                .checked_sub(1)
                .is_some_and(|p| bytes[p].is_ascii_alphanumeric() || bytes[p] == b'_')
        {
            Some(i + 2)
        } else if bytes[i] == b'r'
            && !i
                .checked_sub(1)
                .is_some_and(|p| bytes[p].is_ascii_alphanumeric() || bytes[p] == b'_')
        {
            Some(i + 1)
        } else {
            None
        };
        if let Some(mut j) = raw_prefix {
            let mut hashes = 0usize;
            while j < len && bytes[j] == b'#' {
                hashes += 1;
                j += 1;
            }
            if j < len && bytes[j] == b'"' {
                out.push_str(&src[i..=j]);
                j += 1;
                while j < len {
                    if bytes[j] == b'"'
                        && j + hashes < len
                        && bytes[j + 1..j + 1 + hashes].iter().all(|&b| b == b'#')
                    {
                        out.push_str(&src[j..j + 1 + hashes]);
                        j += 1 + hashes;
                        break;
                    }
                    out.push(if bytes[j] == b'\n' { '\n' } else { ' ' });
                    j += 1;
                }
                i = j;
                continue;
            }
        }
        // Regular string literal: "..." (including b"..." / c"...")
        if bytes[i] == b'"' {
            out.push('"');
            i += 1;
            while i < len {
                if bytes[i] == b'\\' && i + 1 < len {
                    out.push(' ');
                    out.push(if bytes[i + 1] == b'\n' { '\n' } else { ' ' });
                    i += 2;
                    continue;
                }
                if bytes[i] == b'"' {
                    out.push('"');
                    i += 1;
                    break;
                }
                out.push(if bytes[i] == b'\n' { '\n' } else { ' ' });
                i += 1;
            }
            continue;
        }
        // Char / byte literal `'...'` (distinguished from lifetime `'a`)
        if bytes[i] == b'\'' {
            if bytes.get(i + 1) == Some(&b'\\') {
                out.push('\'');
                i += 1;
                while i < len {
                    if bytes[i] == b'\\' && i + 1 < len {
                        out.push(' ');
                        out.push(if bytes[i + 1] == b'\n' { '\n' } else { ' ' });
                        i += 2;
                        continue;
                    }
                    if bytes[i] == b'\'' {
                        out.push('\'');
                        i += 1;
                        break;
                    }
                    out.push(if bytes[i] == b'\n' { '\n' } else { ' ' });
                    i += 1;
                }
                continue;
            }
            let mut chars = src[i + 1..].char_indices();
            if let (Some((_, _ch)), Some((end_idx, '\''))) = (chars.next(), chars.next()) {
                out.push('\'');
                for _ in 0..end_idx {
                    out.push(' ');
                }
                out.push('\'');
                i = i + 1 + end_idx + 1;
                continue;
            }
        }
        let ch = src[i..].chars().next().unwrap();
        out.push(ch);
        i += ch.len_utf8();
    }
    debug_assert_eq!(out.len(), src.len());
    out
}

fn skip_ws(bytes: &[u8], mut i: usize) -> usize {
    while i < bytes.len() && bytes[i].is_ascii_whitespace() {
        i += 1;
    }
    i
}

fn is_ident_continue(b: u8) -> bool {
    b.is_ascii_alphanumeric() || b == b'_'
}

/// If `cleaned[i..]` starts with an outer attribute `#[ ... ]`, return `Some((inner_start, end_bracket))`.
/// Operates on lexically cleaned text so brackets in comments/strings/chars cannot interfere.
fn parse_outer_attr(cleaned: &str, i: usize) -> Option<(usize, usize)> {
    let bytes = cleaned.as_bytes();
    if bytes.get(i) != Some(&b'#') || bytes.get(i + 1) != Some(&b'[') {
        return None;
    }
    let mut depth = 0usize;
    let mut j = i + 1;
    while j < bytes.len() {
        match bytes[j] {
            b'[' => depth += 1,
            b']' => {
                depth -= 1;
                if depth == 0 {
                    return Some((i + 2, j));
                }
            }
            _ => {}
        }
        j += 1;
    }
    None
}

/// Exact `#[cfg(test)]` check (whitespace/newline-insensitive). Anything else such as
/// `#[cfg_attr(any(), cfg(test))]` or `#[cfg(any(test, ...))]` returns `false` (conservative).
fn is_exact_cfg_test(cleaned_inner: &str) -> bool {
    let compact: String = cleaned_inner.chars().filter(|c| !c.is_ascii_whitespace()).collect();
    compact == "cfg(test)"
}

/// Extract the string value from a `#[path = "..."]` attribute (whitespace/newline-insensitive),
/// reading the unblanked literal slice from `raw` via the exact preserved byte offsets.
fn extract_path_attr(raw: &str, cleaned: &str, inner_start: usize, inner_end: usize) -> Option<String> {
    let bytes = cleaned.as_bytes();
    let mut k = skip_ws(bytes, inner_start);
    if !cleaned[k..inner_end].starts_with("path") {
        return None;
    }
    k += 4;
    if k < inner_end && is_ident_continue(bytes[k]) {
        return None;
    }
    k = skip_ws(bytes, k);
    if k >= inner_end || bytes[k] != b'=' {
        return None;
    }
    k = skip_ws(bytes, k + 1);
    if k >= inner_end {
        return None;
    }
    let (val_start, val_end, after) = if bytes[k] == b'"' {
        let close = cleaned[k + 1..inner_end].find('"').map(|rel| k + 1 + rel)?;
        (k + 1, close, close + 1)
    } else if bytes[k] == b'r' {
        let mut h = 0usize;
        let mut j = k + 1;
        while j < inner_end && bytes[j] == b'#' {
            h += 1;
            j += 1;
        }
        if j >= inner_end || bytes[j] != b'"' {
            return None;
        }
        let open = j;
        j += 1;
        let mut close = None;
        while j < inner_end {
            if bytes[j] == b'"'
                && j + h < inner_end
                && bytes[j + 1..j + 1 + h].iter().all(|&b| b == b'#')
            {
                close = Some(j);
                break;
            }
            j += 1;
        }
        let close = close?;
        (open + 1, close, close + 1 + h)
    } else {
        return None;
    };
    if skip_ws(bytes, after) != inner_end {
        return None;
    }
    Some(raw[val_start..val_end].to_string())
}

/// Remove every item annotated with exact `#[cfg(test)]` from lexically cleaned source `cleaned`,
/// blanking stripped bytes to spaces while preserving `\n` so 1-based line numbers remain exact.
pub fn strip_cfg_test_items_cleaned(cleaned: &str) -> String {
    let bytes = cleaned.as_bytes();
    let len = bytes.len();
    let mut out = String::with_capacity(len);
    let mut i = 0usize;
    while i < len {
        if bytes[i] == b'#' && bytes.get(i + 1) == Some(&b'[') {
            let group_start = i;
            let mut j = i;
            let mut has_cfg_test = false;
            while let Some((inner_start, end_bracket)) = parse_outer_attr(cleaned, j) {
                if is_exact_cfg_test(&cleaned[inner_start..end_bracket]) {
                    has_cfg_test = true;
                }
                j = skip_ws(bytes, end_bracket + 1);
                if j >= len || bytes[j] != b'#' || bytes.get(j + 1) != Some(&b'[') {
                    break;
                }
            }
            if !has_cfg_test {
                out.push_str(&cleaned[group_start..j]);
                i = j;
                continue;
            }
            // Skip the entire annotated item (`...;` or `... { ... }` with optional trailing `;`).
            let mut pb_depth = 0usize;
            while j < len {
                match bytes[j] {
                    b'(' | b'[' => pb_depth += 1,
                    b')' | b']' => pb_depth = pb_depth.saturating_sub(1),
                    b';' if pb_depth == 0 => {
                        j += 1;
                        break;
                    }
                    b'{' if pb_depth == 0 => {
                        let mut bd = 0usize;
                        while j < len {
                            match bytes[j] {
                                b'{' => bd += 1,
                                b'}' => {
                                    bd -= 1;
                                    j += 1;
                                    if bd == 0 {
                                        let next = skip_ws(bytes, j);
                                        if next < len && bytes[next] == b';' {
                                            j = next + 1;
                                        }
                                        break;
                                    }
                                    continue;
                                }
                                _ => {}
                            }
                            j += 1;
                        }
                        break;
                    }
                    _ => {}
                }
                j += 1;
            }
            for &b in &bytes[group_start..j] {
                out.push(if b == b'\n' { '\n' } else { ' ' });
            }
            i = j;
            continue;
        }
        let ch = cleaned[i..].chars().next().unwrap();
        out.push(ch);
        i += ch.len_utf8();
    }
    debug_assert_eq!(out.len(), cleaned.len());
    out
}

fn normalize_rel(base: &str, rel: &str) -> String {
    let mut parts: Vec<&str> = if base.is_empty() { Vec::new() } else { base.split('/').collect() };
    for seg in rel.split('/') {
        match seg {
            "" | "." => {}
            ".." => {
                parts.pop();
            }
            s => parts.push(s),
        }
    }
    parts.join("/")
}

/// If `cleaned[start..]` starts an external module declaration `(pub(...)? )? mod <ident>;`
/// (whitespace/newline-insensitive), return `Some((ident, next_offset))`.
fn try_parse_external_mod(cleaned: &str, start: usize) -> Option<(String, usize)> {
    let bytes = cleaned.as_bytes();
    let len = bytes.len();
    let mut j = skip_ws(bytes, start);
    if cleaned[j..].starts_with("pub")
        && j + 3 < len
        && !is_ident_continue(bytes[j + 3])
    {
        j = skip_ws(bytes, j + 3);
        if j < len && bytes[j] == b'(' {
            let mut pd = 0usize;
            while j < len {
                match bytes[j] {
                    b'(' => pd += 1,
                    b')' => {
                        pd -= 1;
                        j += 1;
                        if pd == 0 {
                            break;
                        }
                        continue;
                    }
                    _ => {}
                }
                j += 1;
            }
            j = skip_ws(bytes, j);
        }
    }
    if !cleaned[j..].starts_with("mod") || j + 3 >= len || !bytes[j + 3].is_ascii_whitespace() {
        return None;
    }
    j = skip_ws(bytes, j + 3);
    if j + 2 <= len && &bytes[j..j + 2] == b"r#" {
        j += 2;
    }
    let id_start = j;
    while j < len && is_ident_continue(bytes[j]) {
        j += 1;
    }
    if j == id_start {
        return None;
    }
    let name = cleaned[id_start..j].to_string();
    j = skip_ws(bytes, j);
    if j < len && bytes[j] == b';' {
        Some((name, j + 1))
    } else {
        None
    }
}

/// Classify test-only files using `blank_rust_comments_and_literals` + exact `#[cfg(test)]`
/// attribute matching (whitespace/newline-insensitive). A file is test-only iff at least one
/// `mod` declaration (including split-line `#[path = "..."]`) resolves to it AND EVERY such
/// declaration carries exact `#[cfg(test)]` (or lives inside an exact `#[cfg(test)]` block or
/// test-only parent file). Anything else (`#[cfg_attr(...)]`, `#[cfg(any(test, ...))]`) counts
/// as PRODUCTION.
///
/// Returns `(production_corpus, test_only_files)` where each corpus entry is `(rel, prod_cleaned)`
/// with comments, string/char literals, and exact `#[cfg(test)]` items blanked while preserving
/// exact line numbers.
pub fn build_production_corpus(files: &[(String, String)]) -> (Vec<(String, String)>, BTreeSet<String>) {
    let cleaned_files: Vec<(&str, &str, String)> = files
        .iter()
        .map(|(rel, raw)| (rel.as_str(), raw.as_str(), blank_rust_comments_and_literals(raw)))
        .collect();
    let file_set: BTreeSet<&str> = files.iter().map(|(r, _)| r.as_str()).collect();
    let mut incoming: BTreeMap<String, Vec<(String, bool)>> = BTreeMap::new();

    for &(file_rel, raw, ref cleaned) in &cleaned_files {
        let bytes = cleaned.as_bytes();
        let len = bytes.len();
        let parent = file_rel.rsplit_once('/').map_or("", |(p, _)| p);
        let stem = file_rel
            .rsplit_once('/')
            .map_or(file_rel, |(_, f)| f)
            .strip_suffix(".rs")
            .unwrap_or("");
        let is_dir_mod = matches!(file_rel, "lib.rs" | "main.rs" | "src/lib.rs" | "src/main.rs")
            || file_rel.ends_with("/mod.rs")
            || file_rel.starts_with("bin/")
            || file_rel.starts_with("src/bin/");
        let sub_dir = if is_dir_mod {
            parent.to_string()
        } else if parent.is_empty() {
            stem.to_string()
        } else {
            format!("{parent}/{stem}")
        };

        let mut i = 0usize;
        let mut cfg_block_depth = 0usize;
        let mut attr_cfg_test = false;
        let mut attr_path: Option<String> = None;

        while i < len {
            i = skip_ws(bytes, i);
            if i >= len {
                break;
            }
            // Skip inner attributes `#![...]`
            if bytes[i] == b'#' && bytes.get(i + 1) == Some(&b'!') && bytes.get(i + 2) == Some(&b'[') {
                let mut d = 0usize;
                let mut j = i + 2;
                while j < len {
                    match bytes[j] {
                        b'[' => d += 1,
                        b']' => {
                            d -= 1;
                            j += 1;
                            if d == 0 {
                                break;
                            }
                            continue;
                        }
                        _ => {}
                    }
                    j += 1;
                }
                i = j;
                continue;
            }
            // Outer attribute `#[...]`
            if let Some((inner_start, end_bracket)) = parse_outer_attr(cleaned, i) {
                if is_exact_cfg_test(&cleaned[inner_start..end_bracket]) {
                    attr_cfg_test = true;
                }
                if let Some(p) = extract_path_attr(raw, cleaned, inner_start, end_bracket) {
                    attr_path = Some(p);
                }
                i = end_bracket + 1;
                continue;
            }
            // External `mod <ident>;` declaration
            if let Some((name, next_i)) = try_parse_external_mod(cleaned, i) {
                let gated = attr_cfg_test || cfg_block_depth > 0;
                let mut cands = if let Some(p) = &attr_path {
                    vec![normalize_rel(parent, p), normalize_rel(&sub_dir, p)]
                } else {
                    vec![
                        normalize_rel(&sub_dir, &format!("{name}.rs")),
                        normalize_rel(&sub_dir, &format!("{name}/mod.rs")),
                    ]
                };
                cands.sort();
                cands.dedup();
                for cand in cands {
                    if file_set.contains(cand.as_str()) {
                        incoming.entry(cand).or_default().push((file_rel.to_string(), gated));
                    }
                }
                attr_cfg_test = false;
                attr_path = None;
                i = next_i;
                continue;
            }
            // Non-external item annotated with exact `#[cfg(test)]`: enter its brace block if any.
            if attr_cfg_test && cfg_block_depth == 0 {
                let mut j = i;
                let mut pb_depth = 0usize;
                while j < len {
                    match bytes[j] {
                        b'(' | b'[' => pb_depth += 1,
                        b')' | b']' => pb_depth = pb_depth.saturating_sub(1),
                        b';' if pb_depth == 0 => {
                            j += 1;
                            break;
                        }
                        b'{' if pb_depth == 0 => {
                            cfg_block_depth = 1;
                            j += 1;
                            break;
                        }
                        _ => {}
                    }
                    j += 1;
                }
                attr_cfg_test = false;
                attr_path = None;
                i = j;
                continue;
            }
            attr_cfg_test = false;
            attr_path = None;

            if cfg_block_depth > 0 {
                if bytes[i] == b'{' {
                    cfg_block_depth += 1;
                    i += 1;
                    continue;
                }
                if bytes[i] == b'}' {
                    cfg_block_depth -= 1;
                    i += 1;
                    continue;
                }
            }
            if is_ident_continue(bytes[i]) {
                while i < len && is_ident_continue(bytes[i]) {
                    i += 1;
                }
            } else {
                let ch = cleaned[i..].chars().next().unwrap();
                i += ch.len_utf8();
            }
        }
    }

    let mut test_only = BTreeSet::new();
    let mut changed = true;
    while changed {
        changed = false;
        for (rel, _) in files {
            if !test_only.contains(rel)
                && incoming
                    .get(rel)
                    .is_some_and(|d| !d.is_empty() && d.iter().all(|(s, g)| *g || test_only.contains(s)))
            {
                test_only.insert(rel.clone());
                changed = true;
            }
        }
    }

    let corpus = cleaned_files
        .into_iter()
        .filter(|(rel, _, _)| !test_only.contains(*rel))
        .map(|(rel, _, cleaned)| (rel.to_string(), strip_cfg_test_items_cleaned(&cleaned)))
        .collect();
    (corpus, test_only)
}

/// Extract all `impl ... <type_name>` blocks from lexically cleaned, `#[cfg(test)]`-stripped `prod`.
/// Returns `(extracted_impls, remainder)`.
pub fn extract_impl_blocks_for_type(prod: &str, type_name: &str) -> (String, String) {
    let bytes = prod.as_bytes();
    let len = prod.len();
    let mut extracted = String::new();
    let mut remainder = String::with_capacity(len);
    let mut cursor = 0usize;
    let mut i = 0usize;
    while i + 4 <= len {
        let is_impl = &bytes[i..i + 4] == b"impl"
            && (i == 0 || !is_ident_continue(bytes[i - 1]))
            && (i + 4 < len && (bytes[i + 4].is_ascii_whitespace() || bytes[i + 4] == b'<'));
        if is_impl {
            let mut j = i + 4;
            let mut brace = None;
            while j < len {
                if bytes[j] == b';' {
                    break;
                }
                if bytes[j] == b'{' {
                    brace = Some(j);
                    break;
                }
                j += 1;
            }
            if let Some(bopen) = brace {
                let hdr = &prod[i..bopen];
                let hdr_no_where = hdr
                    .match_indices("where")
                    .find(|&(pos, _)| {
                        (pos == 0 || !is_ident_continue(hdr.as_bytes()[pos - 1]))
                            && hdr.as_bytes().get(pos + 5).is_some_and(|b| b.is_ascii_whitespace())
                    })
                    .map_or(hdr, |(pos, _)| &hdr[..pos]);
                let target = hdr_no_where.rsplit_once(" for ").map_or(hdr_no_where, |(_, rhs)| rhs);
                let targets_type = target.match_indices(type_name).any(|(pos, _)| {
                    (pos == 0 || !is_ident_continue(target.as_bytes()[pos - 1]))
                        && (pos + type_name.len() == target.len()
                            || !is_ident_continue(target.as_bytes()[pos + type_name.len()]))
                });
                if targets_type {
                    let mut depth = 0usize;
                    let mut bend = None;
                    for (rel, ch) in prod[bopen..].char_indices() {
                        if ch == '{' {
                            depth += 1;
                        } else if ch == '}' {
                            depth -= 1;
                            if depth == 0 {
                                bend = Some(bopen + rel);
                                break;
                            }
                        }
                    }
                    if let Some(end) = bend {
                        remainder.push_str(&prod[cursor..i]);
                        extracted.push_str(&prod[i..=end]);
                        extracted.push('\n');
                        cursor = end + 1;
                        i = cursor;
                        continue;
                    }
                }
            }
        }
        i += 1;
    }
    remainder.push_str(&prod[cursor..]);
    (extracted, remainder)
}

/// Expected `#[cfg(test)]`-only split files under `src/driver/**`, `src/supervisor/**`, and
/// `src/rt_core/executor/**`.
pub const SPLIT_TEST_ONLY_FILES: &[&str] = &[
    "driver/tx_chokepoint_tests.rs",
    "supervisor/observation_snapshot_tests.rs",
    "supervisor/driver_transitions/panic_disable_tests.rs",
    "supervisor/terminal_capture/tests.rs",
    "supervisor/streams/target_tests.rs",
    "rt_core/executor/tests.rs",
];

/// Assert every expected split test-only module file (with optional `prefix`, e.g. `""` or `"src/"`)
/// is classified as test-only by [`build_production_corpus`].
pub fn assert_split_test_only_files(test_only: &BTreeSet<String>, prefix: &str) -> usize {
    for rel in SPLIT_TEST_ONLY_FILES {
        let full = format!("{prefix}{rel}");
        assert!(
            test_only.contains(&full),
            "{full} must be included solely via #[cfg(test)] mod declarations"
        );
    }
    SPLIT_TEST_ONLY_FILES.len()
}

/// Remove the single function definition matching `sig_prefix` (from `sig_prefix` through its
/// matching closing `}`) from lexically cleaned production text `prod`, panicking if `sig_prefix`
/// does not appear or appears more than once.
fn strip_unique_fn_by_signature(prod: &str, sig_prefix: &str, rel: &str) -> String {
    let mut matches = prod.match_indices(sig_prefix);
    let Some((start, _)) = matches.next() else {
        panic!("missing expected definition `{sig_prefix}` in {rel}");
    };
    assert!(
        matches.next().is_none(),
        "duplicate definition `{sig_prefix}` in {rel}"
    );
    let bopen = prod[start..]
        .find('{')
        .map(|rel_idx| start + rel_idx)
        .unwrap_or_else(|| panic!("missing `{{` for `{sig_prefix}` in {rel}"));
    let mut depth = 0usize;
    let mut bend = None;
    for (rel_idx, ch) in prod[bopen..].char_indices() {
        if ch == '{' {
            depth += 1;
        } else if ch == '}' {
            depth -= 1;
            if depth == 0 {
                bend = Some(bopen + rel_idx);
                break;
            }
        }
    }
    let end = bend.unwrap_or_else(|| panic!("unbalanced braces for `{sig_prefix}` in {rel}"));
    let mut out = String::with_capacity(prod.len() - (end + 1 - start));
    out.push_str(&prod[..start]);
    out.push_str(&prod[end + 1..]);
    out
}

/// Audit production supervisor motion-start modules using the shared lexical cleaner +
/// `#[cfg(test)]`-aware corpus: verify no production file re-samples `current_admission_stamp`
/// or `capture_admission_stamp` (narrowing the two definition sites to their exact signatures),
/// verify negative fixtures are rejected, and verify every `(rel, sig_prefix)` in
/// `required_signatures` requires `Admitted` by value.
/// Returns `(audited_file_count, checked_sig_count, test_only_checked)`.
pub fn audit_supervisor_admission_stamps(
    manifest_dir: &Path,
    required_signatures: &[(&str, &str)],
) -> (usize, usize, usize) {
    let src_dir = manifest_dir.join("src");
    let mut rs_paths = Vec::new();
    collect_rs_files(&src_dir, &mut rs_paths);
    let src_files: Vec<(String, String)> = rs_paths
        .iter()
        .map(|p| {
            let rel = p.strip_prefix(manifest_dir).unwrap().to_string_lossy().replace('\\', "/");
            (rel, std::fs::read_to_string(p).unwrap())
        })
        .collect();

    let run_audit = |files: &[(String, String)]| {
        let (corpus, test_only) = build_production_corpus(files);
        let test_only_n = assert_split_test_only_files(&test_only, "src/");
        let audited_exact = [
            "src/supervisor/motion.rs",
            "src/gravity_comp.rs",
            "src/poses.rs",
            "src/backlash.rs",
            "src/grasp.rs",
            "src/place.rs",
            "src/gripper_calib.rs",
            "src/gripper_baseline.rs",
        ];
        let audited_prefixes = [
            "src/supervisor/actions/",
            "src/supervisor/streams/",
            "src/supervisor/driver_transitions/",
        ];
        let mut audited_count = 0usize;
        for (rel, prod) in &corpus {
            let in_audited = audited_exact.contains(&rel.as_str())
                || audited_prefixes.iter().any(|pfx| rel.starts_with(pfx));
            if in_audited {
                audited_count += 1;
                assert!(
                    !prod.contains("current_admission_stamp") && !prod.contains("capture_admission_stamp"),
                    "{rel} must never re-sample an admission stamp in production code"
                );
            }
            if rel == "src/supervisor.rs" || rel.starts_with("src/supervisor/") {
                let remainder = match rel.as_str() {
                    "src/supervisor/state_init.rs" => strip_unique_fn_by_signature(
                        prod,
                        "pub fn current_admission_stamp(&self) -> AdmissionStamp",
                        rel,
                    ),
                    "src/supervisor/ownership.rs" => strip_unique_fn_by_signature(
                        prod,
                        "pub fn capture_admission_stamp(&self) -> AdmissionStamp",
                        rel,
                    ),
                    _ => prod.clone(),
                };
                assert!(
                    !remainder.contains("current_admission_stamp")
                        && !remainder.contains("capture_admission_stamp"),
                    "{rel} must never re-sample or define an admission stamp outside its single definition signature"
                );
            }
        }
        (corpus, audited_count, test_only_n)
    };

    let (corpus, audited_count, test_only_n) = run_audit(&src_files);
    // Negative fixture 1: re-sampling inside split `src/supervisor/actions/**`
    let mut bad_actions = src_files.clone();
    bad_actions.push((
        "src/supervisor/actions/injected_resample.rs".into(),
        "impl SupervisorInner { fn sneaky(&self) { let _ = self.current_admission_stamp(); } }".into(),
    ));
    assert!(
        std::panic::catch_unwind(|| { let _ = run_audit(&bad_actions); }).is_err(),
        "must reject current_admission_stamp re-sampling inside split src/supervisor/actions/**"
    );

    // Negative fixture 2: re-sampling inside `src/supervisor/state_init.rs` outside its single definition
    let mut bad_state_init = src_files.clone();
    if let Some((_, content)) = bad_state_init.iter_mut().find(|(r, _)| r == "src/supervisor/state_init.rs") {
        content.push_str("\nimpl SupervisorInner { fn sneaky_resample(&self) { let _ = self.current_admission_stamp(); } }\n");
    }
    assert!(
        std::panic::catch_unwind(|| { let _ = run_audit(&bad_state_init); }).is_err(),
        "must reject current_admission_stamp re-sampling inside src/supervisor/state_init.rs"
    );

    // Negative fixture 3: re-sampling inside `src/supervisor/ownership.rs` outside its single definition
    let mut bad_ownership = src_files;
    if let Some((_, content)) = bad_ownership.iter_mut().find(|(r, _)| r == "src/supervisor/ownership.rs") {
        content.push_str("\nimpl ArmSupervisor { fn sneaky_capture(&self) { let _ = self.capture_admission_stamp(); } }\n");
    }
    assert!(
        std::panic::catch_unwind(|| { let _ = run_audit(&bad_ownership); }).is_err(),
        "must reject capture_admission_stamp re-sampling inside src/supervisor/ownership.rs"
    );

    let corpus_map: BTreeMap<&str, &str> =
        corpus.iter().map(|(k, v)| (k.as_str(), v.as_str())).collect();
    for &(rel, sig_prefix) in required_signatures {
        let prod = corpus_map
            .get(rel)
            .unwrap_or_else(|| panic!("missing production corpus entry for {rel}"));
        let idx = prod.find(sig_prefix).unwrap_or_else(|| panic!("missing {sig_prefix} in {rel}"));
        let sig_slice = &prod[idx..prod[idx..].find('{').map_or(prod.len(), |o| idx + o)];
        assert!(
            sig_slice.contains("Admitted"),
            "{rel}::{sig_prefix} lacks Admitted parameter: {sig_slice}"
        );
    }
    (audited_count, required_signatures.len(), test_only_n)
}

/// Partition `clean` (already comment/literal/test-stripped) around the unique function definition
/// matching `fn_prefix` (e.g. `"fn emit_pos_force_frame("`) into `(outside_compact, body_compact)`.
pub fn partition_unique_fn_compact(clean: &str, fn_prefix: &str) -> (String, String) {
    let matches: Vec<usize> = clean.match_indices(fn_prefix).map(|(idx, _)| idx).collect();
    assert_eq!(
        matches.len(),
        1,
        "expected exactly one `{fn_prefix}` definition, found {}",
        matches.len()
    );
    let fn_start = matches[0];
    let body_open = clean[fn_start..]
        .find('{')
        .map(|rel| fn_start + rel)
        .unwrap_or_else(|| panic!("missing opening brace for `{fn_prefix}`"));
    let mut depth = 0usize;
    let mut body_end = None;
    for (rel, ch) in clean[body_open..].char_indices() {
        match ch {
            '{' => depth += 1,
            '}' => {
                depth -= 1;
                if depth == 0 {
                    body_end = Some(body_open + rel);
                    break;
                }
            }
            _ => {}
        }
    }
    let body_end = body_end.unwrap_or_else(|| panic!("missing closing brace for `{fn_prefix}`"));
    let body = &clean[body_open..=body_end];
    let outside = format!("{}{}", &clean[..fn_start], &clean[body_end + 1..]);
    let compact = |s: &str| -> String { s.chars().filter(|c| !c.is_ascii_whitespace()).collect() };
    (compact(&outside), compact(body))
}

/// True iff `compact_lower` (whitespace-stripped, lowercased production source) contains a hex
/// literal token equal to `hex_token` (e.g. `"0x307"` or `"0x300"`) not extended by another hex
/// digit (so unrelated CJK codepoints like `0x3005`/`0x3007` are ignored while `0x300`, `0x300u32`,
/// `0x300+id`, and `0x307` are all caught).
pub fn has_hex_literal_token(compact_lower: &str, hex_token: &str) -> bool {
    let bytes = compact_lower.as_bytes();
    for (idx, _) in compact_lower.match_indices(hex_token) {
        let after = idx + hex_token.len();
        let next_is_hex = bytes.get(after).is_some_and(|b| b.is_ascii_hexdigit());
        if !next_is_hex {
            return true;
        }
    }
    false
}

/// Strip the balanced `{ ... }` bodies (and headers from `fn_prefix`) of every allow-listed
/// function from `clean` (comment/literal/`#[cfg(test)]`-stripped source), asserting each
/// allow-listed function exists once, and return `(outside_all_compact, per_fn_body_compact)`.
pub fn partition_allowlisted_fns_compact<'a>(
    clean: &str,
    allowlist: &[(&'a str, &str)],
) -> (String, Vec<(&'a str, String)>) {
    let mut ranges: Vec<(usize, usize, &'a str, String)> = Vec::with_capacity(allowlist.len());
    let compact = |s: &str| -> String { s.chars().filter(|c| !c.is_ascii_whitespace()).collect() };
    for &(fn_prefix, _why_safe) in allowlist {
        let matches: Vec<usize> = clean.match_indices(fn_prefix).map(|(idx, _)| idx).collect();
        assert_eq!(
            matches.len(),
            1,
            "expected exactly one allow-listed `{fn_prefix}` definition, found {}",
            matches.len()
        );
        let fn_start = matches[0];
        let body_open = clean[fn_start..]
            .find('{')
            .map(|rel| fn_start + rel)
            .unwrap_or_else(|| panic!("missing opening brace for allow-listed `{fn_prefix}`"));
        let mut depth = 0usize;
        let mut body_end = None;
        for (rel, ch) in clean[body_open..].char_indices() {
            match ch {
                '{' => depth += 1,
                '}' => {
                    depth -= 1;
                    if depth == 0 {
                        body_end = Some(body_open + rel);
                        break;
                    }
                }
                _ => {}
            }
        }
        let body_end =
            body_end.unwrap_or_else(|| panic!("missing closing brace for allow-listed `{fn_prefix}`"));
        ranges.push((fn_start, body_end, fn_prefix, compact(&clean[body_open..=body_end])));
    }
    ranges.sort_by_key(|(start, _, _, _)| *start);
    let mut outside = String::with_capacity(clean.len());
    let mut cursor = 0usize;
    let mut bodies = Vec::with_capacity(ranges.len());
    for (start, end, name, body) in ranges {
        assert!(start >= cursor, "overlapping allow-listed function `{name}`");
        outside.push_str(&clean[cursor..start]);
        cursor = end + 1;
        bodies.push((name, body));
    }
    outside.push_str(&clean[cursor..]);
    (compact(&outside), bodies)
}

/// Source-level single-emitter audit for Damiao J7 `PosForce` (`0x307`) frames across the full
/// `src/` production corpus (including combined `src/driver/**` and `src/supervisor.rs` +
/// `src/supervisor/**` corpora), plus self-checks and negative fixtures.
///
/// Returns `(corpus_files, test_only_checked, negative_fixtures_verified, owner_emit_calls)`.
pub fn audit_pos_force_single_emitter(manifest_dir: &Path) -> (usize, usize, usize, usize) {
    // Self-check: verify multi-line splits, raw 0x307 / 0x300 / CanFrame literals, and unlisted
    // `emit_pos_force_frame(` callers inside driver.rs are ALL caught, while comments / literals /
    // `#[cfg(test)]` items are ignored.
    let synthetic = r#"
        impl Demo {
            // damiao::build_pos_force_frame(0x300, 7, 0.0, 0, 0);
            fn emit_pos_force_frame(&mut self) {
                let _s = "build_pos_force_frame(0x307)";
                damiao::
                    build_pos_force_frame(0x300, 7, 0.0, 0, 0);
            }
            fn sneaky_build(&mut self) {
                build_pos_force_frame
                    (0x300, 7, 0.0, 0, 0);
            }
            fn ok_ret(&self) -> CanFrame {
                damiao::build_pos_vel_frame(0x100, 1, 0.0, 1.0)
            }
            fn sneaky_raw(&mut self) {
                let _raw = CanFrame { id: 0x307, dlc: 8 };
                let _ctor = CanFrame::new(0x307, &[]);
                let _base = 0x300 + 7;
                self.emit_pos_force_frame();
            }
        }
        #[cfg(test)]
        mod tests {
            fn t() { let _ = (0x307, CanFrame { id: 0x300 }, build_pos_force_frame(0x300, 7, 0.0, 0, 0)); }
        }
    "#;
    let syn_prod = strip_cfg_test_items_cleaned(&blank_rust_comments_and_literals(synthetic));
    let (syn_out, syn_in) = partition_unique_fn_compact(&syn_prod, "fn emit_pos_force_frame(");
    assert_eq!(syn_in.matches("build_pos_force_frame(").count(), 1);
    assert_eq!(
        syn_out.matches("build_pos_force_frame(").count(),
        1,
        "must catch multi-line build_pos_force_frame( outside emitter: {syn_out}"
    );
    let syn_out_lower = syn_out.to_ascii_lowercase();
    assert!(has_hex_literal_token(&syn_out_lower, "0x307"), "must catch raw 0x307 in driver.rs");
    assert!(has_hex_literal_token(&syn_out_lower, "0x300"), "must catch raw 0x300 in driver.rs");
    assert!(!has_hex_literal_token("0x3005|0x3007", "0x300"), "must not trip on 0x3005/0x3007 CJK ranges");
    let count_raw_can_frame_ctors = |compact_src: &str| -> usize {
        let struct_lits = compact_src
            .match_indices("CanFrame{")
            .filter(|&(idx, _)| !compact_src[..idx].ends_with("->"))
            .count();
        struct_lits + compact_src.matches("CanFrame::new").count()
    };
    assert_eq!(
        count_raw_can_frame_ctors(&syn_out),
        2,
        "must catch raw CanFrame literal + CanFrame::new (ignoring `-> CanFrame {{`)"
    );
    assert_eq!(
        syn_out.matches("emit_pos_force_frame(").count(),
        1,
        "must catch unlisted emit_pos_force_frame( caller in driver.rs"
    );

    let src_root = manifest_dir.join("src");
    let mut paths = Vec::new();
    collect_rs_files(&src_root, &mut paths);
    assert!(!paths.is_empty(), "expected Rust source files under src/");
    let files: Vec<(String, String)> = paths
        .iter()
        .map(|p| {
            let rel = p
                .strip_prefix(&src_root)
                .expect("relative under src/")
                .to_string_lossy()
                .replace('\\', "/");
            (
                rel,
                std::fs::read_to_string(p).unwrap_or_else(|e| panic!("read {}: {e}", p.display())),
            )
        })
        .collect();

    let assert_pos_force_single_emitter = |src_files: &[(String, String)]| -> (usize, usize, usize) {
        let (corpus, test_only) = build_production_corpus(src_files);
        let test_only_n = assert_split_test_only_files(&test_only, "");
        assert!(test_only_n >= 6, "expected >= 6 split test-only files, got {test_only_n}");

        let mut total_driver_build_sites = 0usize;
        let mut total_owner_emit_j7_calls = 0usize;
        let mut all_driver_prod = String::new();
        let mut damiao_prod = String::new();
        let mut outside_damiao_driver_prod = String::new();
        let mut all_supervisor_prod = String::new();
        const DRIVER_EMIT_J7_FILES: &[&str] = &[
            "driver/ext.rs",
            "driver/zero_offset.rs",
            "driver/can_servo/gripper_j7.rs",
            "driver/can_servo/engine/holds.rs",
        ];

        for (rel, prod) in &corpus {
            let compact: String = prod.chars().filter(|c| !c.is_ascii_whitespace()).collect();
            let compact_lower = compact.to_ascii_lowercase();

            // Raw CAN ID `0x307` is forbidden across ALL production source files, INCLUDING driver/**,
            // codec.rs, and table.rs.
            assert!(
                !has_hex_literal_token(&compact_lower, "0x307"),
                "production file src/{rel} must not hardcode CAN ID 0x307"
            );

            if rel == "driver/can_servo/damiao/codec.rs" {
                assert_eq!(compact.matches("build_pos_force_frame(").count(), 1, "src/{rel} must contain only the build_pos_force_frame definition");
                assert!(compact.contains("pub(crate)fnbuild_pos_force_frame(_token:&crate::driver::PosForceSendToken,"), "build_pos_force_frame in src/{rel} must be pub(crate) and sealed by &PosForceSendToken");
                assert!(!compact.contains("pubfnbuild_pos_force_frame("), "build_pos_force_frame must not be publicly callable without PosForceSendToken");
                assert!(!has_hex_literal_token(&compact_lower, "0x300"), "production file src/{rel} must not hardcode PosForce base CAN ID 0x300");
                assert_eq!(compact.matches("PosForceSendToken(").count(), 0, "production file src/{rel} must not construct PosForceSendToken");
                assert_eq!(compact.matches("pos_force_emitter::").count(), 0, "production file src/{rel} must not reference pos_force_emitter::");
                assert_eq!(compact.matches("emit_pos_force_j7(").count(), 0, "production file src/{rel} must not call emit_pos_force_j7(");
                assert_eq!(compact.matches("emit_and_merge_pos_force_j7(").count(), 0, "production file src/{rel} must not call emit_and_merge_pos_force_j7(");
                continue;
            }

            if rel == "driver/can_servo/damiao/table.rs" {
                assert_eq!(count_raw_can_frame_ctors(&compact), 0, "src/{rel} must not hand-construct raw CanFrame literals/constructors in production code");
                assert_eq!(compact.matches("build_pos_force_frame(").count(), 0, "production file src/{rel} must not call build_pos_force_frame(");
                assert_eq!(compact.matches("PosForceSendToken(").count(), 0, "production file src/{rel} must not construct PosForceSendToken");
                assert_eq!(compact.matches("pos_force_emitter::").count(), 0, "production file src/{rel} must not reference pos_force_emitter::");
                assert_eq!(compact.matches("emit_pos_force_j7(").count(), 0, "production file src/{rel} must not call emit_pos_force_j7(");
                assert_eq!(compact.matches("emit_and_merge_pos_force_j7(").count(), 0, "production file src/{rel} must not call emit_and_merge_pos_force_j7(");
                let without_const = compact.replacen("pubconstPOS_FORCE_BASE_ID:u16=0x300;", "", 1);
                assert!(!has_hex_literal_token(&without_const.to_ascii_lowercase(), "0x300"), "production file src/{rel} must not hardcode PosForce base CAN ID 0x300 outside POS_FORCE_BASE_ID");
                continue;
            }

            // Raw base ID `0x300` is forbidden across ALL production source files outside damiao/table.rs.
            assert!(
                !has_hex_literal_token(&compact_lower, "0x300"),
                "production file src/{rel} must not hardcode PosForce base CAN ID 0x300"
            );

            if rel == "driver.rs" || rel.starts_with("driver/") {
                all_driver_prod.push_str(prod);
                all_driver_prod.push('\n');
                let (dm_impls, rem) = extract_impl_blocks_for_type(prod, "DamiaoArmDriver");
                damiao_prod.push_str(&dm_impls);
                outside_damiao_driver_prod.push_str(&rem);
                if !DRIVER_EMIT_J7_FILES.contains(&rel.as_str()) {
                    assert_eq!(compact.matches("emit_pos_force_j7(").count(), 0, "production file src/{rel} must not call emit_pos_force_j7(");
                    assert_eq!(compact.matches("emit_and_merge_pos_force_j7(").count(), 0, "production file src/{rel} must not call emit_and_merge_pos_force_j7(");
                }
                continue;
            }

            // Every other production source file in src/: ZERO POS_FORCE_BASE_ID / build_pos_force_frame / pos_force_emitter.
            assert_eq!(compact.matches("build_pos_force_frame(").count(), 0, "production file src/{rel} must not call build_pos_force_frame(");
            assert_eq!(compact.matches("POS_FORCE_BASE_ID").count(), 0, "production file src/{rel} must not reference POS_FORCE_BASE_ID");
            assert_eq!(compact.matches("PosForceSendToken(").count(), 0, "production file src/{rel} must not construct PosForceSendToken");
            assert_eq!(compact.matches("pos_force_emitter::").count(), 0, "production file src/{rel} must not reference pos_force_emitter::");

            if rel == "supervisor.rs" || rel.starts_with("supervisor/") {
                all_supervisor_prod.push_str(prod);
                all_supervisor_prod.push('\n');
            } else {
                assert_eq!(compact.matches("emit_pos_force_j7(").count(), 0, "production file src/{rel} must not call emit_pos_force_j7(");
                assert_eq!(compact.matches("emit_and_merge_pos_force_j7(").count(), 0, "production file src/{rel} must not call emit_and_merge_pos_force_j7(");
                assert_eq!(compact.matches("emit_j7_tick_epilogue(").count(), 0, "production file src/{rel} must not call emit_j7_tick_epilogue(");
            }
        }

        // Combined supervisor.rs + supervisor/** production assertions.
        let (outside_merge, inside_merge) =
            partition_unique_fn_compact(&all_supervisor_prod, "fn emit_and_merge_pos_force_j7(");
        assert_eq!(inside_merge.matches("emit_pos_force_j7(").count(), 1, "SupervisorInner::emit_and_merge_pos_force_j7 must call emit_pos_force_j7( once");
        assert_eq!(outside_merge.matches("emit_pos_force_j7(").count(), 0, "src/supervisor/** must have ZERO emit_pos_force_j7( calls outside emit_and_merge_pos_force_j7");
        total_owner_emit_j7_calls += inside_merge.matches("emit_pos_force_j7(").count();

        let (outside_epilogue, inside_epilogue) =
            partition_unique_fn_compact(&all_supervisor_prod, "fn emit_j7_tick_epilogue(");
        assert_eq!(inside_epilogue.matches("emit_and_merge_pos_force_j7(").count(), 1, "emit_j7_tick_epilogue must call emit_and_merge_pos_force_j7( once");
        assert_eq!(outside_epilogue.matches("emit_and_merge_pos_force_j7(").count(), 1, "emit_and_merge_pos_force_j7 must have no callers outside emit_j7_tick_epilogue");

        let (outside_tick, inside_tick) =
            partition_unique_fn_compact(&all_supervisor_prod, "fn tick_control_inner(");
        assert_eq!(inside_tick.matches("emit_j7_tick_epilogue(").count(), 1, "tick_control_inner must call emit_j7_tick_epilogue( exactly once");
        assert_eq!(outside_tick.matches("emit_j7_tick_epilogue(").count(), 1, "emit_j7_tick_epilogue must have no callers outside tick_control_inner");

        // Combined driver.rs + driver/** production assertions.
        let driver_compact: String = all_driver_prod.chars().filter(|c| !c.is_ascii_whitespace()).collect();
        assert_eq!(count_raw_can_frame_ctors(&driver_compact), 0, "src/driver/** must not hand-construct raw CanFrame literals/constructors in production code");

        let (outside_build, inside_build) = partition_unique_fn_compact(&all_driver_prod, "fn build_wire_frame(");
        assert_eq!(inside_build.matches("build_pos_force_frame(").count(), 1, "pos_force_emitter::build_wire_frame must contain EXACTLY ONE build_pos_force_frame( call");
        assert_eq!(outside_build.matches("build_pos_force_frame(").count(), 0, "src/driver/** must have ZERO build_pos_force_frame( calls outside pos_force_emitter::build_wire_frame");
        total_driver_build_sites += inside_build.matches("build_pos_force_frame(").count();

        let (outside_send_frame, inside_send_frame) = partition_unique_fn_compact(&all_driver_prod, "fn send_frame<");
        assert_eq!(inside_send_frame.matches("PosForceSendToken(").count(), 1, "pos_force_emitter::send_frame must construct PosForceSendToken(()) once");
        assert_eq!(outside_send_frame.matches("PosForceSendToken(").count(), 1, "outside send_frame, only `struct PosForceSendToken(())` may contain `PosForceSendToken(`");
        assert!(outside_send_frame.contains("pub(crate)structPosForceSendToken(())"), "PosForceSendToken must be a private-field tuple struct inside private mod pos_force_emitter");
        assert!(!driver_compact.contains("pubmodpos_force_emitter"), "mod pos_force_emitter must remain private");
        assert!(!driver_compact.contains("pub(crate)modpos_force_emitter"), "mod pos_force_emitter must not be pub(crate)");

        const POS_FORCE_BASE_ID_ALLOWLIST: &[(&str, &str)] = &[
            ("fn build_wire_frame(", "Sole production constructor inside mod pos_force_emitter calling damiao::build_pos_force_frame"),
            ("fn frame_pos_force_joint(", "Read-only CAN ID predicate used by DamiaoArmDriver::send submission guard"),
            ("fn is_pos_force_freeze_frame(", "Read-only bit-for-bit freeze payload predicate (constructs no frame)"),
            ("fn validate_pos_force_target_static(", "Pure static validation returning expected CAN ID (constructs no frame)"),
            ("fn process_rx_frame(", "Read-only SocketCAN local-echo RX filter (drops echoed 0x300+id TX frames)"),
            ("fn receive_feedback(", "Read-only last_target_frames CAN ID match for standalone recovery speed lookup"),
        ];
        let (outside_base_id, _) = partition_allowlisted_fns_compact(&all_driver_prod, POS_FORCE_BASE_ID_ALLOWLIST);
        assert_eq!(outside_base_id.matches("POS_FORCE_BASE_ID").count(), 0, "src/driver/** references POS_FORCE_BASE_ID outside its explicit allow-list");

        const NARROW_EMITTER_CALLERS: &[(&str, &str, &str)] = &[
            ("fn finish_pos_force_readback(", "pos_force_emitter::emit_pre_enable_hold(", "Pre-enable stationary hold during torque-on handshake right after CTRL_MODE readback"),
            ("fn write_modes_send(", "pos_force_emitter::emit_mode_switch_hold(", "Immediate hold frame directly following a CTRL_MODE register switch"),
            ("fn write_modes_confirmed(", "pos_force_emitter::emit_mode_switch_hold(", "Immediate hold frame directly following a confirmed CTRL_MODE register switch"),
            ("fn receive_feedback(", "pos_force_emitter::emit_standalone_recovery_hold(", "Standalone-driver recovery only"),
        ];
        let narrow_allowlist: Vec<(&str, &str)> = NARROW_EMITTER_CALLERS.iter().map(|&(fn_sig, _, why)| (fn_sig, why)).collect();
        let (outside_narrow, narrow_bodies) = partition_allowlisted_fns_compact(&all_driver_prod, &narrow_allowlist);
        for &(_, api, _) in NARROW_EMITTER_CALLERS {
            assert_eq!(outside_narrow.matches(api).count(), 0, "src/driver/** calls {api} outside its explicit allow-list");
        }
        for (fn_name, body) in &narrow_bodies {
            let &(_, api, _) = NARROW_EMITTER_CALLERS.iter().find(|&&(sig, _, _)| sig == *fn_name).unwrap_or_else(|| panic!("unexpected narrow allow-list entry {fn_name}"));
            assert_eq!(body.matches(api).count(), 1, "allow-listed {fn_name} expected exactly 1 {api} call");
        }

        let outside_dm_compact: String = outside_damiao_driver_prod
            .chars()
            .filter(|c| !c.is_ascii_whitespace())
            .collect::<String>()
            .replacen("pub(crate)usegripper_j7::pos_force_emitter::PosForceSendToken;", "", 1)
            .replacen("fnpos_force_token(&self)->Option<&pos_force_emitter::PosForceSendToken>{None}", "", 1);
        assert_eq!(outside_dm_compact.matches("pos_force_emitter::").count(), 0, "src/driver/** must have ZERO pos_force_emitter:: calls outside DamiaoArmDriver");

        const EMIT_TICK_ALLOWLIST: &[(&str, &str)] = &[
            ("fn emit_pos_force_j7(", "PosForceExt trait entrypoint called once per tick from SupervisorInner tick epilogue"),
            ("fn write_estop_hold_bounded_impl(", "Direct-driver fallback when external_pos_force_emitter == false"),
            ("fn write_joint_targets_bounded_impl(", "Direct-driver fallback when external_pos_force_emitter == false"),
            ("fn drain_pending_tx(", "Direct-driver fallback when external_pos_force_emitter == false"),
        ];
        let (outside_emit_tick, emit_tick_bodies) = partition_allowlisted_fns_compact(&damiao_prod, EMIT_TICK_ALLOWLIST);
        assert_eq!(outside_emit_tick.matches("pos_force_emitter::emit_tick(").count(), 0, "src/driver/** calls pos_force_emitter::emit_tick( outside its explicit allow-list");
        for (fn_name, body) in emit_tick_bodies {
            assert!(body.matches("pos_force_emitter::emit_tick(").count() >= 1, "allow-listed {fn_name} expected at least 1 pos_force_emitter::emit_tick( call");
        }

        assert_eq!(total_driver_build_sites, 1, "expected exactly 1 production build_pos_force_frame call site across src/");
        assert_eq!(total_owner_emit_j7_calls, 1, "expected exactly 1 owner-side emit_pos_force_j7 call site across src/");
        (corpus.len(), test_only_n, total_owner_emit_j7_calls)
    };

    let (corpus_n, test_only_n, owner_calls) = assert_pos_force_single_emitter(&files);

    // Negative fixtures (11 total: 8 original + 3 for split supervisor / executor/tests.rs):
    let mut neg_checked = 0usize;
    let mut bad_split_path = files.clone();
    bad_split_path.push(("driver/leak_mod.rs".into(), "#[\n  path =\n    \"tx_chokepoint_tests.rs\"\n]\nmod\n  leak\n;".into()));
    assert!(std::panic::catch_unwind(|| assert_pos_force_single_emitter(&bad_split_path)).is_err(), "must reject split-line ungated #[path] include");
    neg_checked += 1;

    let mut bad_cfg_attr = files.clone();
    bad_cfg_attr.push(("driver/leak_cfg_attr.rs".into(), "#[cfg_attr(any(), cfg(test))]\n#[path = \"tx_chokepoint_tests.rs\"]\nmod leak;".into()));
    assert!(std::panic::catch_unwind(|| assert_pos_force_single_emitter(&bad_cfg_attr)).is_err(), "must treat #[cfg_attr(any(), cfg(test))] as production");
    neg_checked += 1;

    let mut bad_comment_brace = files.clone();
    bad_comment_brace.push(("driver/can_servo/brace_hide.rs".into(), "#[cfg(test)]\nmod t {\n    /* { */\n}\nfn sneaky() -> u16 { 0x307 }".into()));
    assert!(std::panic::catch_unwind(|| assert_pos_force_single_emitter(&bad_comment_brace)).is_err(), "/* {{ */ inside #[cfg(test)] mod must not hide following production 0x307");
    neg_checked += 1;

    let mut bad_table_0x307 = files.clone();
    if let Some((_, s)) = bad_table_0x307.iter_mut().find(|(r, _)| r == "driver/can_servo/damiao/table.rs") {
        s.push_str("\npub fn sneaky() -> CanFrame { CanFrame::new_standard(0x307, &[0; 8]).unwrap() }\n");
    }
    assert!(std::panic::catch_unwind(|| assert_pos_force_single_emitter(&bad_table_0x307)).is_err(), "must reject raw 0x307 frame in damiao/table.rs");
    neg_checked += 1;

    let mut bad_sibling_emit = files.clone();
    bad_sibling_emit.push(("driver/can_servo/new_sibling.rs".into(), "fn sneaky(d: &mut dyn PosForceExt) { let _ = d.emit_pos_force_j7(intent, stamp); }".into()));
    assert!(std::panic::catch_unwind(|| assert_pos_force_single_emitter(&bad_sibling_emit)).is_err(), "must reject emit_pos_force_j7 caller in a new driver sibling module");
    neg_checked += 1;

    let mut bad_gripper_ref = files.clone();
    if let Some((_, s)) = bad_gripper_ref.iter_mut().find(|(r, _)| r == "driver/can_servo/gripper_j7.rs") {
        s.push_str("\nfn sneaky_extra_emitter_ref() { let _ = pos_force_emitter::authorize_kind; }\n");
    }
    assert!(std::panic::catch_unwind(|| assert_pos_force_single_emitter(&bad_gripper_ref)).is_err(), "must reject extra pos_force_emitter:: reference in gripper_j7.rs outside the emitter");
    neg_checked += 1;

    let mut bad_build = files.clone();
    bad_build.push(("driver/can_servo/injected_pf.rs".into(), "fn sneaky(t: &PosForceSendToken) { let _ = damiao::build_pos_force_frame(t, 1, 7, 0.0, 0, 1); }".into()));
    assert!(std::panic::catch_unwind(|| assert_pos_force_single_emitter(&bad_build)).is_err(), "must reject build_pos_force_frame( in src/driver/**");
    neg_checked += 1;

    let mut bad_emit_tick = files.clone();
    bad_emit_tick.push(("driver/can_servo/injected_tick.rs".into(), "impl<C: CanTransport> DamiaoArmDriver<C> { fn sneaky(&mut self) { let _ = pos_force_emitter::emit_tick(); } }".into()));
    assert!(std::panic::catch_unwind(|| assert_pos_force_single_emitter(&bad_emit_tick)).is_err(), "must reject unlisted emit_tick( in DamiaoArmDriver");
    neg_checked += 1;

    let mut bad_sup_emit = files.clone();
    bad_sup_emit.push(("supervisor/injected_emit.rs".into(), "impl SupervisorInner { fn sneaky(&mut self, d: &mut dyn PosForceExt) { let _ = d.emit_pos_force_j7(intent, stamp); } }".into()));
    assert!(std::panic::catch_unwind(|| assert_pos_force_single_emitter(&bad_sup_emit)).is_err(), "must reject emit_pos_force_j7( in another supervisor leaf");
    neg_checked += 1;

    let mut bad_sup_merge = files.clone();
    bad_sup_merge.push(("supervisor/injected_merge.rs".into(), "impl SupervisorInner { fn sneaky(&mut self) { self.emit_and_merge_pos_force_j7(); } }".into()));
    assert!(std::panic::catch_unwind(|| assert_pos_force_single_emitter(&bad_sup_merge)).is_err(), "must reject emit_and_merge_pos_force_j7( outside emit_j7_tick_epilogue");
    neg_checked += 1;

    let mut bad_exec_tests_leak = files;
    bad_exec_tests_leak.push(("rt_core/executor/leak_tests.rs".into(), "#[path = \"tests.rs\"]\nmod leak;".into()));
    assert!(std::panic::catch_unwind(|| assert_pos_force_single_emitter(&bad_exec_tests_leak)).is_err(), "must reject ungated #[path = \"tests.rs\"] include of executor/tests.rs");
    neg_checked += 1;

    (corpus_n, test_only_n, neg_checked, owner_calls)
}
