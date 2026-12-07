#!/usr/bin/env bash
# ==============================================================================
# stage_model_assets.sh - arm profiles, URDFs and cockpit 3D meshes of the rebot-teleop package
#
# Usage: stage_model_assets.sh <repo root> <share dir>
#
# Copies into <share dir> (the package's /usr/share/rebot-teleop):
#   profile/{rebot-b601dm,so_arm101,rebot_b601_rs,rebot_b601_rs_bench1,star_arm102,star_arm102_bench1}.json
#   assets/reBot-DevArm_gripper.urdf   + assets/meshes/          B601-DM
#   assets/so101_new_calib.urdf        + assets/so101_meshes/    SO-ARM101
#   assets/ReBot_Arm_RS.urdf           + assets/b601rs_meshes/   B601-RS
#   assets/star_arm102.placeholder.urdf                          Star ARM102 (placeholder)
# and fails when a declared file is missing, a profile's "urdf" does not resolve inside <share dir>
# or its "urdf_sha256" does not match, a profile's ui.model names an unstaged URDF or manifest, or a
# manifest's "bytes" differs from its arm.bin. Profiles are parsed as JSON (python3).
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
copy "${REPO_ROOT}/profiles/rebot_b601_rs_bench1.json" "${SHARE}/profile/rebot_b601_rs_bench1.json"
copy "${REPO_ROOT}/profiles/star_arm102.json" "${SHARE}/profile/star_arm102.json"
copy "${REPO_ROOT}/profiles/star_arm102_bench1.json" "${SHARE}/profile/star_arm102_bench1.json"
copy "${REPO_ROOT}/kits/fashionstar/profile/star_arm102.placeholder.urdf" "${SHARE}/assets/star_arm102.placeholder.urdf"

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

# every staged profile that names a URDF must find it (with the declared hash) inside the package, and a declared
# ui.model must name a staged URDF and mesh manifest. The JSON is parsed (top-level fields only), so the layout of
# the file (one line or pretty-printed) does not matter.
command -v python3 >/dev/null || fail "python3 is needed to check the staged profiles"
python3 - "${SHARE}" <<'PY' || fail "staged profile check failed"
import hashlib, json, os, sys
share = os.path.realpath(sys.argv[1])
bad = []
for name in sorted(os.listdir(os.path.join(share, "profile"))):
    if not name.endswith(".json"):
        continue
    path = os.path.join(share, "profile", name)
    try:
        p = json.load(open(path, encoding="utf-8"))
    except ValueError as e:
        bad.append(f"{name}: not valid JSON ({e})"); continue
    if not isinstance(p, dict):
        bad.append(f"{name}: not a JSON object"); continue
    rel = p.get("urdf")
    if rel is not None:
        u = os.path.realpath(os.path.join(share, "profile", str(rel)))
        if not u.startswith(share + os.sep):
            bad.append(f"{name} urdf {rel} is outside the package")
        elif not os.path.isfile(u):
            bad.append(f"{name} names urdf {rel}, not in the package")
        elif p.get("urdf_sha256") and hashlib.sha256(open(u, "rb").read()).hexdigest() != p["urdf_sha256"]:
            bad.append(f"{name} urdf_sha256 does not match {rel}")
    model = (p.get("ui") or {}).get("model") if isinstance(p.get("ui"), dict) else None
    if isinstance(model, dict):
        for key in ("urdf", "mesh_manifest"):
            f = os.path.realpath(os.path.join(share, "assets", str(model.get(key, ""))))
            if not f.startswith(share + os.sep) or not os.path.isfile(f):
                bad.append(f"{name} ui.model.{key} {model.get(key)} is not a staged asset")
for b in bad:
    print("Error: " + b, file=sys.stderr)
sys.exit(1 if bad else 0)
PY
