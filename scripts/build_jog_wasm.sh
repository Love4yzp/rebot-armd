#!/usr/bin/env bash
# Build the cockpit's jog WASM module (armd.wasm with the jog and sandbox exports,
# wasm-jog-spec 1.3 / 4). The same artifact is embedded in armd (ARMD_JOG_WASM, build.rs) by
# scripts/build_deb.sh and checked by CI (scripts/jog_wasm_parity.mjs).
#
#   scripts/build_jog_wasm.sh [OUT]      default OUT: target/jog-wasm/armd_jog.wasm
#
# One build path, no optional post-processing: CI and build_deb.sh produce the same bytes
# from the same tree and toolchain. Set ARMD_JOG_WASM_SHA256 to require a known artifact.
set -euo pipefail
root="$(cd "$(dirname "$0")/.." && pwd)"
out="${1:-$root/target/jog-wasm/armd_jog.wasm}"
mkdir -p "$(dirname "$out")"
rustup target list --installed 2>/dev/null | grep -qx wasm32-unknown-unknown \
  || rustup target add wasm32-unknown-unknown
# its own target dir: the armd build that embeds the artifact must not wait on this lock
CARGO_TARGET_DIR="$root/target/jog-wasm/cargo" \
  cargo rustc --manifest-path "$root/Cargo.toml" --locked --lib --release \
  --target wasm32-unknown-unknown --no-default-features --crate-type cdylib
src="$root/target/jog-wasm/cargo/wasm32-unknown-unknown/release/armd.wasm"
cp "$src" "$out"
sha="$(sha256sum "$out" | cut -d' ' -f1)"
if [ -n "${ARMD_JOG_WASM_SHA256:-}" ] && [ "$sha" != "$ARMD_JOG_WASM_SHA256" ]; then
  echo "jog wasm: sha256 $sha differs from ARMD_JOG_WASM_SHA256 $ARMD_JOG_WASM_SHA256" >&2
  exit 1
fi
echo "jog wasm: $out $(wc -c <"$out") bytes sha256 $(sha256sum "$out" | cut -d' ' -f1)"
