//! Assembles the cockpit page (`src/api/index.html` + fragments under `src/api/cockpit/`) into
//! `$OUT_DIR/cockpit/index.html`, which `src/api/mod.rs` serves through `include_str!`.
//! The splice rules are in `src/api/cockpit/assembler/assemble.rs`.

#[path = "src/api/cockpit/assembler/assemble.rs"]
mod assemble;

use std::path::PathBuf;

fn main() {
    let api_dir = PathBuf::from("src/api");
    println!("cargo:rerun-if-changed=build.rs");
    println!("cargo:rerun-if-changed=src/api/index.html");
    println!("cargo:rerun-if-changed=src/api/cockpit");
    let assembled = assemble::assemble(&api_dir).unwrap_or_else(|e| panic!("cockpit assembly failed: {e}"));
    for rel in &assembled.fragments {
        println!("cargo:rerun-if-changed=src/api/{rel}");
    }
    let out_dir = PathBuf::from(std::env::var_os("OUT_DIR").expect("OUT_DIR")).join("cockpit");
    std::fs::create_dir_all(&out_dir).expect("create $OUT_DIR/cockpit");
    std::fs::write(out_dir.join("index.html"), assembled.page).expect("write $OUT_DIR/cockpit/index.html");
    jog_build_id();
}

/// Sources whose content defines the jog's numerical behaviour and ABI.
const JOG_SOURCES: &[&str] = &[
    "src/jog/mod.rs",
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
