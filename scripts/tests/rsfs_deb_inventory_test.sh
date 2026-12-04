#!/usr/bin/env bash
# Deb inventory and staging check for RobStride (B601-RS) and FashionStar (Star ARM102)
# assets without building a deb package.
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/../.." && pwd)"
TMP_SHARE="$(mktemp -d)"
trap 'rm -rf "${TMP_SHARE}"' EXIT

bash -n "${REPO_ROOT}/scripts/build_deb.sh"
bash -n "${REPO_ROOT}/scripts/stage_model_assets.sh"
sh -n "${REPO_ROOT}/kits/recamera-b601dm/packaging/rootfs/etc/init.d/K92rebot-teleop"
bash "${REPO_ROOT}/scripts/build_deb.sh" --dry-run >/dev/null

# Stage all profiles, URDFs, and meshes using the exact staging script build_deb.sh invokes.
"${REPO_ROOT}/scripts/stage_model_assets.sh" "${REPO_ROOT}" "${TMP_SHARE}"

REQUIRED_ASSETS=(
    profile/rebot-b601dm.json
    profile/so_arm101.json
    profile/rebot_b601_rs.json
    profile/rebot_b601_rs_bench1.json
    profile/star_arm102.json
    profile/star_arm102_bench1.json
    assets/reBot-DevArm_gripper.urdf
    assets/meshes/manifest.json
    assets/meshes/arm.bin
    assets/meshes/NOTICE.md
    assets/so101_new_calib.urdf
    assets/so101_meshes/manifest.json
    assets/so101_meshes/arm.bin
    assets/so101_meshes/NOTICE.md
    assets/ReBot_Arm_RS.urdf
    assets/b601rs_meshes/manifest.json
    assets/b601rs_meshes/arm.bin
    assets/b601rs_meshes/NOTICE.md
    assets/b601rs_meshes/LICENSE-CERN-OHL-W-2.0.txt
    assets/star_arm102.placeholder.urdf
)

for rel in "${REQUIRED_ASSETS[@]}"; do
    if [ ! -f "${TMP_SHARE}/${rel}" ]; then
        echo "FAIL: staged share dir lacks ${rel}" >&2
        exit 1
    fi
done

# Verify build_deb.sh's dpkg-deb -c content check lists every RS/FS kit asset.
for rel in \
    profile/rebot_b601_rs.json \
    profile/rebot_b601_rs_bench1.json \
    profile/star_arm102.json \
    profile/star_arm102_bench1.json \
    assets/ReBot_Arm_RS.urdf \
    assets/b601rs_meshes/manifest.json \
    assets/b601rs_meshes/arm.bin \
    assets/b601rs_meshes/NOTICE.md \
    assets/star_arm102.placeholder.urdf; do
    if ! grep -Fq "${rel}" "${REPO_ROOT}/scripts/build_deb.sh"; then
        echo "FAIL: scripts/build_deb.sh content check omits ${rel}" >&2
        exit 1
    fi
done

# Verify staged RS/FS profiles contain required transport sections.
python3 - "${TMP_SHARE}" <<'PY'
import json, os, sys
share = sys.argv[1]
rs = json.load(open(os.path.join(share, "profile/rebot_b601_rs.json"), encoding="utf-8"))
assert "robstride" in rs and rs["robstride"]["host_id"] == 253 and len(rs["robstride"]["joints"]) == 6
rs_b1 = json.load(open(os.path.join(share, "profile/rebot_b601_rs_bench1.json"), encoding="utf-8"))
assert rs_b1["dof"] == 1 and rs_b1["robstride"]["host_id"] == 253 and len(rs_b1["robstride"]["joints"]) == 1 and rs_b1["robstride"]["joints"][0]["motor_id"] == 127
fs = json.load(open(os.path.join(share, "profile/star_arm102.json"), encoding="utf-8"))
assert "fashionstar" in fs and fs["fashionstar"]["baud_rate"] == 115200 and len(fs["fashionstar"]["joints"]) == 6
assert "half_duplex" in fs["fashionstar"]
fs_b1 = json.load(open(os.path.join(share, "profile/star_arm102_bench1.json"), encoding="utf-8"))
assert fs_b1["dof"] == 1 and fs_b1["fashionstar"]["baud_rate"] == 115200 and len(fs_b1["fashionstar"]["joints"]) == 1
assert "half_duplex" in fs_b1["fashionstar"]
PY

echo "Staged deb inventory (${#REQUIRED_ASSETS[@]} assets verified):"
(cd "${TMP_SHARE}" && find profile assets -type f | sort | sed 's/^/  \/usr\/share\/rebot-teleop\//')
echo "rsfs_deb_inventory_test: PASS"
