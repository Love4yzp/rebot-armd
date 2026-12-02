#!/usr/bin/env bash
# Build the cockpit's jog WASM module (armd.wasm with the jog and sandbox exports,
# wasm-jog-spec 1.3 / 4). The same artifact is embedded in armd (ARMD_JOG_WASM, build.rs) by
# scripts/build_deb.sh and checked by CI (scripts/jog_wasm_parity.mjs).
#
#   scripts/build_jog_wasm.sh [OUT]      default OUT: target/jog-wasm/armd_jog.wasm
#
# wasm-opt (binaryen) shrinks the module when it is on PATH; the build is the same without it.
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
if command -v wasm-opt >/dev/null 2>&1; then
  wasm-opt -Oz --strip-debug "$src" -o "$out"
else
  cp "$src" "$out"
fi
echo "jog wasm: $out $(wc -c <"$out") bytes sha256 $(sha256sum "$out" | cut -d' ' -f1)"
