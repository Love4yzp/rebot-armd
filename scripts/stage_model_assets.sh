#!/usr/bin/env bash
# ==============================================================================
# stage_model_assets.sh - arm profiles, URDFs and cockpit 3D meshes of the rebot-teleop package
#
# Usage: stage_model_assets.sh <repo root> <share dir>
#
# Copies into <share dir> (the package's /usr/share/rebot-teleop):
#   profile/{rebot-b601dm,so_arm101,rebot_b601_rs}.json
#   assets/reBot-DevArm_gripper.urdf + assets/meshes/          B601-DM
#   assets/so101_new_calib.urdf      + assets/so101_meshes/    SO-ARM101
#   assets/ReBot_Arm_RS.urdf         + assets/b601rs_meshes/   B601-RS
# and fails when a declared file is missing, a profile's "urdf" does not resolve inside <share dir>
# or its "urdf_sha256" does not match, or a manifest's "bytes" differs from its arm.bin.
# Called by scripts/build_deb.sh; the cockpit 3D view test stages a package layout with it.
# ==============================================================================
set -euo pipefail

REPO_ROOT="${1:?repo root}"
SHARE="${2:?share dir}"
KIT_ASSETS="${REPO_ROOT}/kits/recamera-b601dm/packaging/rootfs/usr/share/rebot-teleop/assets"

fail() { echo "Error: $*" >&2; exit 1; }
need() { [ -f "$1" ] || fail "declared model asset missing: $1"; }
copy() { need "$1"; mkdir -p "$(dirname "$2")"; cp -f "$1" "$2"; }

mkdir -p "${SHARE}/profile" "${SHARE}/assets"

# profile json -> share path (profiles name their URDF relative to their own directory)
copy "${REPO_ROOT}/kits/recamera-b601dm/profile/rebot-b601dm.json" "${SHARE}/profile/rebot-b601dm.json"
copy "${REPO_ROOT}/profiles/so_arm101.json" "${SHARE}/profile/so_arm101.json"
copy "${REPO_ROOT}/profiles/rebot_b601_rs.json" "${SHARE}/profile/rebot_b601_rs.json"

# <urdf> <mesh folder> <source of the urdf> <source of the mesh folder> <files of the mesh folder>
stage_model() {
    local urdf="$1" dir="$2" urdf_src="$3" dir_src="$4"; shift 4
    copy "${urdf_src}" "${SHARE}/assets/${urdf}"
    for f in "$@"; do copy "${dir_src}/${f}" "${SHARE}/assets/${dir}/${f}"; done
    local want got
    want="$(sed -n -E 's/^ *"bytes": *([0-9]+),?$/\1/p' "${SHARE}/assets/${dir}/manifest.json" | head -n1)"
    got="$(wc -c < "${SHARE}/assets/${dir}/arm.bin" | tr -d ' ')"
    [ -n "${want}" ] && [ "${want}" = "${got}" ] || fail "${dir}/manifest.json bytes ${want:-?} != arm.bin ${got}"
    echo "      Model ${urdf} + ${dir}/ (arm.bin ${got} B)"
}
stage_model reBot-DevArm_gripper.urdf meshes "${KIT_ASSETS}/reBot-DevArm_gripper.urdf" "${KIT_ASSETS}/meshes" \
    manifest.json arm.bin NOTICE.md LICENSE-CERN-OHL-W-2.0.txt
stage_model so101_new_calib.urdf so101_meshes "${REPO_ROOT}/assets/so101_new_calib.urdf" "${REPO_ROOT}/assets/so101_meshes" \
    manifest.json arm.bin NOTICE.md
stage_model ReBot_Arm_RS.urdf b601rs_meshes "${REPO_ROOT}/assets/ReBot_Arm_RS.urdf" "${REPO_ROOT}/assets/b601rs_meshes" \
    manifest.json arm.bin NOTICE.md LICENSE-CERN-OHL-W-2.0.txt

# every staged profile that names a URDF must find it (with the declared hash) inside the package
for p in "${SHARE}"/profile/*.json; do
    rel="$(sed -n -E 's/^ *"urdf": *"([^"]+)",?$/\1/p' "$p" | head -n1)"
    [ -n "${rel}" ] || continue
    u="${SHARE}/profile/${rel}"
    [ -f "${u}" ] || fail "$(basename "$p") names urdf ${rel}, not in the package"
    case "$(cd "$(dirname "${u}")" && pwd -P)/" in "$(cd "${SHARE}" && pwd -P)/"*) ;; *) fail "$(basename "$p") urdf ${rel} is outside the package" ;; esac
    sha="$(sed -n -E 's/^ *"urdf_sha256": *"([0-9a-f]+)",?$/\1/p' "$p" | head -n1)"
    if [ -n "${sha}" ]; then
        [ "$(sha256sum "${u}" | awk '{print $1}')" = "${sha}" ] || fail "$(basename "$p") urdf_sha256 does not match ${rel}"
    fi
done
