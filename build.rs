//! Assembles the cockpit page (`src/api/index.html` + fragments under `src/api/cockpit/`) into
//! `$OUT_DIR/cockpit/index.html`, pre-gzips static web assets and the optional jog WASM module
//! deterministically at build time (fixed mtime = 0, no filename, OS = 255), and computes
//! `ARMD_JOG_BUILD_ID`.
//! The splice rules are in `src/api/cockpit/assembler/assemble.rs`.

#[path = "src/api/cockpit/assembler/assemble.rs"]
mod assemble;

use std::io::Write;
use std::path::{Path, PathBuf};

fn main() {
    let out_root = PathBuf::from(std::env::var_os("OUT_DIR").expect("OUT_DIR"));
    let api_dir = PathBuf::from("src/api");
    println!("cargo:rerun-if-changed=build.rs");
    println!("cargo:rerun-if-changed=src/api/index.html");
    println!("cargo:rerun-if-changed=src/api/cockpit");
    let assembled = assemble::assemble(&api_dir).unwrap_or_else(|e| panic!("cockpit assembly failed: {e}"));
    for rel in &assembled.fragments {
        println!("cargo:rerun-if-changed=src/api/{rel}");
    }
    let cockpit_dir = out_root.join("cockpit");
    std::fs::create_dir_all(&cockpit_dir).expect("create $OUT_DIR/cockpit");
    let index_bytes = assembled.page.as_bytes();
    std::fs::write(cockpit_dir.join("index.html"), index_bytes).expect("write $OUT_DIR/cockpit/index.html");
    let index_gz = gzip_deterministic(index_bytes);
    std::fs::write(cockpit_dir.join("index.html.gz"), &index_gz).expect("write $OUT_DIR/cockpit/index.html.gz");

    let assets_dir = out_root.join("assets");
    std::fs::create_dir_all(&assets_dir).expect("create $OUT_DIR/assets");
    let (jmuxer_plain_etag, jmuxer_gz_etag) =
        gzip_file("src/api/vendor/jmuxer.min.js", &assets_dir.join("jmuxer.min.js.gz"));
    let (jog_js_plain_etag, jog_js_gz_etag) =
        gzip_file("src/api/jog_wasm.js", &assets_dir.join("jog_wasm.js.gz"));
    let index_plain_etag = etag_plain(index_bytes);
    let index_gz_etag = etag_gzip(&index_gz);
    let etags_rs = format!(
        "pub const INDEX_HTML_ETAG_PLAIN: &str = {index_plain_etag:?};\n\
         pub const INDEX_HTML_ETAG_GZIP: &str = {index_gz_etag:?};\n\
         pub const JMUXER_JS_ETAG_PLAIN: &str = {jmuxer_plain_etag:?};\n\
         pub const JMUXER_JS_ETAG_GZIP: &str = {jmuxer_gz_etag:?};\n\
         pub const JOG_WASM_JS_ETAG_PLAIN: &str = {jog_js_plain_etag:?};\n\
         pub const JOG_WASM_JS_ETAG_GZIP: &str = {jog_js_gz_etag:?};\n"
    );
    std::fs::write(assets_dir.join("etags.rs"), etags_rs).expect("write $OUT_DIR/assets/etags.rs");

    jog_build_id();
    embed_jog_wasm(&out_root);
}

fn fnv1a64(bytes: &[u8]) -> u64 {
    let mut h = 0xcbf2_9ce4_8422_2325u64;
    for b in bytes {
        h = (h ^ u64::from(*b)).wrapping_mul(0x0100_0000_01b3);
    }
    h
}

fn etag_plain(bytes: &[u8]) -> String {
    format!("\"{:016x}\"", fnv1a64(bytes))
}

fn etag_gzip(bytes: &[u8]) -> String {
    format!("\"{:016x}-gzip\"", fnv1a64(bytes))
}

/// Deterministic RFC 1952 gzip stream: fixed mtime=0, no FNAME/FCOMMENT, OS=255 (unknown).
fn gzip_deterministic(plain: &[u8]) -> Vec<u8> {
    let mut enc = flate2::GzBuilder::new()
        .mtime(0)
        .operating_system(255)
        .write(Vec::new(), flate2::Compression::best());
    enc.write_all(plain).expect("gzip write");
    enc.finish().expect("gzip finish")
}

fn gzip_file(rel: &str, out_gz: &Path) -> (String, String) {
    println!("cargo:rerun-if-changed={rel}");
    let plain = std::fs::read(rel).unwrap_or_else(|e| panic!("read {rel}: {e}"));
    let gz = gzip_deterministic(&plain);
    std::fs::write(out_gz, &gz).unwrap_or_else(|e| panic!("write {}: {e}", out_gz.display()));
    (etag_plain(&plain), etag_gzip(&gz))
}

/// Sources whose content defines the jog's numerical behaviour and ABI.
const JOG_SOURCES: &[&str] = &[
    "src/jog/mod.rs",
    "src/jog/floor.rs",
    "src/jog/lag.rs",
    "src/jog/snapshot.rs",
    "src/jog/step.rs",
    "src/jog/selftest.rs",
    "src/wasm_api/jog.rs",
    "src/chain.rs",
    "src/chain/geometry.rs",
    "src/kinematics.rs",
];

/// `ARMD_JOG_BUILD_ID`: FNV-1a 64 over the jog sources, equal in armd and in the WASM module
/// built from the same tree (src/wasm_api/jog.rs `BUILD_ID`).
fn jog_build_id() {
    let mut h = 0xcbf2_9ce4_8422_2325u64;
    for rel in JOG_SOURCES {
        println!("cargo:rerun-if-changed={rel}");
        let data = std::fs::read(rel).unwrap_or_else(|e| panic!("read {rel}: {e}"));
        for b in rel.as_bytes().iter().chain(&data) {
            h = (h ^ u64::from(*b)).wrapping_mul(0x0100_0000_01b3);
        }
    }
    println!("cargo:rustc-env=ARMD_JOG_BUILD_ID=jog1-{}-{h:016x}", std::env::var("CARGO_PKG_VERSION").unwrap_or_default());
}

/// `$OUT_DIR/jog_wasm.rs`: the jog WASM artifact named by `ARMD_JOG_WASM`
/// (scripts/build_jog_wasm.sh), plus its pre-gzipped form and ETags, or `None` when the
/// variable is absent (`wasm_jog` unavailable).
fn embed_jog_wasm(out_root: &Path) {
    println!("cargo:rerun-if-env-changed=ARMD_JOG_WASM");
    let out = out_root.join("jog_wasm.rs");
    let body = match std::env::var("ARMD_JOG_WASM").ok().filter(|p| !p.is_empty()) {
        Some(path) => {
            let abs = std::fs::canonicalize(&path).unwrap_or_else(|e| panic!("ARMD_JOG_WASM={path}: {e}"));
            println!("cargo:rerun-if-changed={}", abs.display());
            let plain = std::fs::read(&abs).unwrap_or_else(|e| panic!("read {}: {e}", abs.display()));
            let gz = gzip_deterministic(&plain);
            let gz_out = out_root.join("jog_wasm.wasm.gz");
            std::fs::write(&gz_out, &gz).expect("write $OUT_DIR/jog_wasm.wasm.gz");
            let plain_etag = etag_plain(&plain);
            let gz_etag = etag_gzip(&gz);
            format!(
                "pub const JOG_WASM: Option<&[u8]> = Some(include_bytes!({:?}));\n\
                 pub const JOG_WASM_GZ: Option<&[u8]> = Some(include_bytes!({:?}));\n\
                 pub const JOG_WASM_ETAG_PLAIN: Option<&str> = Some({plain_etag:?});\n\
                 pub const JOG_WASM_ETAG_GZIP: Option<&str> = Some({gz_etag:?});\n",
                abs.display().to_string(),
                gz_out.display().to_string(),
            )
        }
        None => concat!(
            "pub const JOG_WASM: Option<&[u8]> = None;\n",
            "pub const JOG_WASM_GZ: Option<&[u8]> = None;\n",
            "pub const JOG_WASM_ETAG_PLAIN: Option<&str> = None;\n",
            "pub const JOG_WASM_ETAG_GZIP: Option<&str> = None;\n",
        )
        .to_string(),
    };
    std::fs::write(out, body).expect("write $OUT_DIR/jog_wasm.rs");
}
