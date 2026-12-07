#!/usr/bin/env bash
# Generate tests/fixtures/torque_pr4a_v166_wire_parity.json directly from a clean
# detached git worktree at tag v1.6.6 (never from the working branch) and stamp
# the JSON header with the resolved tag + commit + generator path.
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
readonly TAG="v1.6.6"
readonly PINNED_COMMIT="9eceb2df01a6b82a1d43c3e0d3d2bfe3f5a25867"
OUT_PATH="${REPO_ROOT}/tests/fixtures/torque_pr4a_v166_wire_parity.json"

while [[ $# -gt 0 ]]; do
    case "$1" in
        --out)
            if [[ $# -lt 2 ]]; then
                echo "error: --out requires a destination path" >&2
                exit 2
            fi
            OUT_PATH="$2"
            shift 2
            ;;
        *)
            echo "error: ref is pinned to ${TAG} (${PINNED_COMMIT}); rejecting argument '$1' (only optional --out <path> is allowed)" >&2
            exit 2
            ;;
    esac
done

TAG_COMMIT="$(git -C "${REPO_ROOT}" rev-parse --verify "${TAG}^{commit}")"
if [[ "${TAG_COMMIT}" != "${PINNED_COMMIT}" ]]; then
    echo "error: tag ${TAG} resolved to ${TAG_COMMIT}, expected pinned commit ${PINNED_COMMIT}" >&2
    exit 1
fi
TMP_WT="$(mktemp -d "${TMPDIR:-/tmp}/armd-v166-parity-XXXXXX")"

cleanup() {
    git -C "${REPO_ROOT}" worktree remove --force "${TMP_WT}" >/dev/null 2>&1 || true
    rm -rf "${TMP_WT}"
}
trap cleanup EXIT

git -C "${REPO_ROOT}" worktree add --detach "${TMP_WT}" "${TAG}" >/dev/null
ACTUAL_HEAD="$(git -C "${TMP_WT}" rev-parse HEAD)"
if [[ "${ACTUAL_HEAD}" != "${TAG_COMMIT}" ]]; then
    echo "error: detached worktree HEAD ${ACTUAL_HEAD} != ${TAG} commit ${TAG_COMMIT}" >&2
    exit 1
fi

cp "${REPO_ROOT}/tests/safety/torque_shadow_pr4a_parity.rs" \
   "${TMP_WT}/tests/safety/torque_shadow_pr4a_parity.rs"
mkdir -p "${TMP_WT}/tests/fixtures"
printf '{}\n' > "${TMP_WT}/tests/fixtures/torque_pr4a_v166_wire_parity.json"

if ! grep -q 'torque_shadow_pr4a_parity.rs' "${TMP_WT}/tests/safety/torque_shadow.rs"; then
    printf '\ninclude!("torque_shadow_pr4a_parity.rs");\n' >> "${TMP_WT}/tests/safety/torque_shadow.rs"
fi

cat >> "${TMP_WT}/tests/safety/torque_shadow_pr4a_parity.rs" <<'EOF'

#[test]
fn gen_v166_parity_fixture_from_tag() {
    let out_path = std::env::var("ARMD_GEN_OUT").expect("ARMD_GEN_OUT");
    let tag = std::env::var("ARMD_GEN_TAG").expect("ARMD_GEN_TAG");
    let tag_commit = std::env::var("ARMD_GEN_TAG_COMMIT").expect("ARMD_GEN_TAG_COMMIT");
    let fixture = pr4a_capture_four_driver_fixture(Pr4aParityFixtureHeader {
        tag,
        tag_commit,
        generated_by: "scripts/gen_v166_parity_fixture.sh".into(),
    });
    let json = serde_json::to_string_pretty(&fixture).expect("serialize parity fixture");
    if let Some(parent) = std::path::Path::new(&out_path).parent() {
        std::fs::create_dir_all(parent).expect("create fixture dir");
    }
    std::fs::write(&out_path, format!("{json}\n")).expect("write parity fixture");
}
EOF

export CARGO_TARGET_DIR="${ARMD_V166_GEN_TARGET_DIR:-${TMP_WT}/target}"
export CARGO_PROFILE_DEV_DEBUG="${CARGO_PROFILE_DEV_DEBUG:-0}"
export CARGO_PROFILE_TEST_DEBUG="${CARGO_PROFILE_TEST_DEBUG:-0}"
export ARMD_GEN_OUT="${OUT_PATH}"
export ARMD_GEN_TAG="${TAG}"
export ARMD_GEN_TAG_COMMIT="${TAG_COMMIT}"

cargo test \
    --manifest-path "${TMP_WT}/Cargo.toml" \
    --features testing \
    --test safety \
    -- torque_shadow::gen_v166_parity_fixture_from_tag --exact --nocapture

python3 - "${OUT_PATH}" "${TAG}" "${TAG_COMMIT}" <<'PY'
import json, sys
path, tag, commit = sys.argv[1], sys.argv[2], sys.argv[3]
with open(path, "r", encoding="utf-8") as fh:
    data = json.load(fh)
hdr = data.get("header")
assert hdr == {
    "tag": tag,
    "tag_commit": commit,
    "generated_by": "scripts/gen_v166_parity_fixture.sh",
}, f"unexpected header: {hdr!r}"
print(f"verified {path}: tag={hdr['tag']} commit={hdr['tag_commit']} scenarios={len(data) - 1}")
PY
