#!/usr/bin/env python3
"""Quantitative MuJoCo parameter sensitivity study for the printed 77 mm STEP dual-suction bracket.

Sweeps the physical unknowns before hardware assembly on B601-DM + SenseCAP ONE PCB:
  1. Dual-cup spacing (32..48 mm, including exact J7-closed 36.4 mm) x landing offset dx (12..24 mm)
     and XY misregistration tolerance against the 10-ray sealing model (pin, 12:00 header, board edge).
  2. Buffer+cup protrusion L_protrude (20..55 mm past STEP front face x=+12.2 mm) x mounting
     orientation (z=-6.5 mm away from wrist camera vs z=+6.5 mm toward wrist camera):
     IK feasibility, joint-limit margins, gravity torque, tray clearance, and camera FOV occlusion.
  3. Vertical pin extraction/re-insertion physics across pre_pin_z (22..32 mm) and XY offset (0..2 mm).
  4. Theoretical mass/CoM delta relative to the 60 g stock B601-DM jaw fingers for `armd.dynamics`.
"""

from __future__ import annotations

import math
import sys
import tempfile
from pathlib import Path

import mujoco
import numpy as np

SIM_ROOT = Path(__file__).resolve().parents[1]
if str(SIM_ROOT) not in sys.path:
    sys.path.insert(0, str(SIM_ROOT))

from rebot_sim.camera import DEFAULT_OFFSET_M, HFOV_DEG, VFOV_DEG, CameraMount, mount_rotation
from rebot_sim.model import Indexer, load_model
from rebot_sim.pack import PackScene, load_scene_pack, load_tool_pack

# Exact STEP geometry (c4136b20-suction_finger_print_ready(1).step) on B601-DM carriages:
CARRIAGE_FRONT_X_M = -0.0648  # left_carriage pos -0.0737 + half_x 0.0089
BRACKET_LEN_X_M = 0.0770      # 77.0 mm STEP total X length
BRACKET_FRONT_X_M = CARRIAGE_FRONT_X_M + BRACKET_LEN_X_M  # +0.0122 m in end_link
BRACKET_Z_ECCENTRICITY_M = 0.0065  # 19.2 mm bolt center - 12.7 mm clamp axis
CARRIAGE_CLOSED_SPACING_M = 0.0364  # 2 * 0.0182 m (left/right_carriage Y in rebot_b601dm_scene.xml)

TRAY_A_XY = (0.260, -0.105)
TRAY_B_XY = (0.260, 0.105)
PICK_Z_M = 0.0065
PRE_PIN_Z_M = 0.028
CLEAR_Z_M = 0.075

# Exact B601-DM planning joint limits from kits/recamera-b601dm/profile/rebot-b601dm.json
JOINT_LIMITS_RAD = np.array([
    [-3.14159, 3.14159],
    [-2.0944, 0.03],
    [-2.61799, 0.04],
    [-3.14159, 3.14159],
    [-2.0944, 2.0944],
    [-6.28318, 6.28318],
])


def _make_step_tool_xml(spacing_m: float, l_protrude_m: float, z_sign: float) -> str:
    hy = spacing_m / 2.0
    cz = z_sign * BRACKET_Z_ECCENTRICITY_M
    # Spine back face sits on the same side as clamp axis (shifted further by ~5.5 mm)
    spine_z = z_sign * 0.0135
    x_flange_c = CARRIAGE_FRONT_X_M + 0.003
    x_spine_c = CARRIAGE_FRONT_X_M + 0.006 + 0.0355
    x_clamp_front_c = BRACKET_FRONT_X_M - 0.005
    x_tcp = BRACKET_FRONT_X_M + l_protrude_m
    x_buf_len = max(0.008, l_protrude_m - 0.015)
    x_buf_c = BRACKET_FRONT_X_M + x_buf_len / 2.0
    x_cup_upper_c = x_tcp - 0.011
    x_cup_lip_c = x_tcp - 0.0035
    return f"""<mujoco model="electronic_sucker_step_study">
  <compiler angle="radian"/>
  <default>
    <geom contype="2" conaffinity="1" condim="4" friction="1.0 0.02 0.002" solref="0.004 1" solimp="0.95 0.99 0.001"/>
  </default>
  <worldbody>
    <geom name="suction_motor_housing" type="box" pos="-0.130 0 0" size="0.0233 0.030 0.030" rgba="0.18 0.20 0.22 1"/>
    <geom name="suction_rail_frame" type="box" pos="-0.092 0 0" size="0.014 0.092 0.016" rgba="0.54 0.72 0.16 1"/>
    <geom name="carriage_right" type="box" pos="-0.0737 {-hy:.5f} 0" size="0.0089 0.0131 0.0192" rgba="0.76 0.78 0.80 1"/>
    <geom name="carriage_left"  type="box" pos="-0.0737 {hy:.5f} 0"  size="0.0089 0.0131 0.0192" rgba="0.76 0.78 0.80 1"/>
    <geom name="flange_r" type="box" pos="{x_flange_c:.5f} {-hy:.5f} 0" size="0.003 0.013 0.0192" rgba="0.14 0.15 0.17 1"/>
    <geom name="flange_l" type="box" pos="{x_flange_c:.5f} {hy:.5f} 0"  size="0.003 0.013 0.0192" rgba="0.14 0.15 0.17 1"/>
    <geom name="spine_r"  type="box" pos="{x_spine_c:.5f} {-hy:.5f} {spine_z:.5f}" size="0.0355 0.009 0.002" rgba="0.14 0.15 0.17 1"/>
    <geom name="spine_l"  type="box" pos="{x_spine_c:.5f} {hy:.5f} {spine_z:.5f}"  size="0.0355 0.009 0.002" rgba="0.14 0.15 0.17 1"/>
    <geom name="clamp_r"  type="cylinder" pos="{x_clamp_front_c:.5f} {-hy:.5f} {cz:.5f}" quat="0.7071068 0 0.7071068 0" size="0.00785 0.005" rgba="0.16 0.17 0.19 1"/>
    <geom name="clamp_l"  type="cylinder" pos="{x_clamp_front_c:.5f} {hy:.5f} {cz:.5f}"  quat="0.7071068 0 0.7071068 0" size="0.00785 0.005" rgba="0.16 0.17 0.19 1"/>
    <geom name="buf_r"    type="cylinder" pos="{x_buf_c:.5f} {-hy:.5f} {cz:.5f}" quat="0.7071068 0 0.7071068 0" size="0.0055 {x_buf_len/2:.5f}" rgba="0.70 0.73 0.76 1"/>
    <geom name="buf_l"    type="cylinder" pos="{x_buf_c:.5f} {hy:.5f} {cz:.5f}"  quat="0.7071068 0 0.7071068 0" size="0.0055 {x_buf_len/2:.5f}" rgba="0.70 0.73 0.76 1"/>
    <geom name="suction_cup_1_upper" type="cylinder" pos="{x_cup_upper_c:.5f} {-hy:.5f} {cz:.5f}" quat="0.7071068 0 0.7071068 0" size="0.007 0.004" rgba="0.84 0.89 0.94 0.85"/>
    <geom name="suction_cup_1_lip"   type="cylinder" pos="{x_cup_lip_c:.5f} {-hy:.5f} {cz:.5f}"   quat="0.7071068 0 0.7071068 0" size="0.007 0.0035" rgba="0.78 0.86 0.94 0.92"/>
    <geom name="suction_cup_2_upper" type="cylinder" pos="{x_cup_upper_c:.5f} {hy:.5f} {cz:.5f}"  quat="0.7071068 0 0.7071068 0" size="0.007 0.004" rgba="0.84 0.89 0.94 0.85"/>
    <geom name="suction_cup_2_lip"   type="cylinder" pos="{x_cup_lip_c:.5f} {hy:.5f} {cz:.5f}"    quat="0.7071068 0 0.7071068 0" size="0.007 0.0035" rgba="0.78 0.86 0.94 0.92"/>
    <site name="tcp"           pos="{x_tcp:.5f} 0 {cz:.5f}"      size="0.004" rgba="1 0.34 0.16 0.8"/>
    <site name="suction_cup_1" pos="{x_tcp:.5f} {-hy:.5f} {cz:.5f}" size="0.003" rgba="0.15 0.75 0.95 0.9"/>
    <site name="suction_cup_2" pos="{x_tcp:.5f} {hy:.5f} {cz:.5f}"  size="0.003" rgba="0.15 0.75 0.95 0.9"/>
    <body name="suction_valve_body" pos="-0.110 0 0">
      <joint name="suction_valve" type="slide" axis="0 1 0" range="-0.06 0.06" damping="2"/>
      <inertial pos="0 0 0" mass="0.01" diaginertia="1e-6 1e-6 1e-6"/>
      <geom name="suction_valve_dummy" type="sphere" size="0.003" rgba="0.2 0.8 0.9 1" contype="0" conaffinity="0"/>
    </body>
  </worldbody>
  <actuator>
    <position name="m7_suction" joint="suction_valve" gear="1" kp="20" dampratio="1" forcerange="-5 5"/>
  </actuator>
</mujoco>
"""


def _build_pack_model(spacing_m: float, l_protrude_m: float, z_sign: float):
    import json

    scene_pack = load_scene_pack("sensecap_one_pcb")
    td = tempfile.TemporaryDirectory(prefix="suction_study_")
    tdir = Path(td.name)
    (tdir / "tool.xml").write_text(_make_step_tool_xml(spacing_m, l_protrude_m, z_sign))
    tj = json.loads((SIM_ROOT / "packs" / "tools" / "electronic_sucker_dual" / "tool.json").read_text())
    x_tcp = round(BRACKET_FRONT_X_M + l_protrude_m, 5)
    cz = round(z_sign * BRACKET_Z_ECCENTRICITY_M, 5)
    hy = round(spacing_m / 2.0, 5)
    tj["tcp_offset"] = [x_tcp, 0.0, cz]
    tj["armd"]["extra_check_points_end_m"] = [
        [x_tcp, -hy, cz],
        [x_tcp, hy, cz],
        [round(BRACKET_FRONT_X_M, 5), -hy, cz],
        [round(BRACKET_FRONT_X_M, 5), hy, cz],
    ]
    tj["armd"]["physical_contact_end_m"] = [x_tcp, 0.0, cz]
    (tdir / "tool.json").write_text(json.dumps(tj, indent=2))
    tool_pack = load_tool_pack(str(tdir))
    model = load_model(scene_pack=scene_pack, tool_pack=tool_pack)
    data = mujoco.MjData(model)
    idx = Indexer(model, tool_pack=tool_pack)
    ps = PackScene(model, scene_pack, tool_pack)
    return td, model, data, idx, ps, tool_pack


def _solve_ik(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    idx: Indexer,
    target_tcp: np.ndarray,
    q_init: np.ndarray | None = None,
    iters: int = 240,
) -> tuple[np.ndarray, float, float]:
    seeds = []
    if q_init is not None:
        seeds.append(q_init.copy())
    seeds.extend([
        np.array([0.0, -0.8, -1.0, 0.0, -0.5, 0.0, 0.0], dtype=float),
        np.array([-0.4, -0.9, -1.2, 0.0, -1.0, 0.0, 0.0], dtype=float),
        np.array([0.4, -0.9, -1.2, 0.0, -1.0, 0.0, 0.0], dtype=float),
    ])
    tcp_sid = model.site("tcp").id
    target_dir_x = np.array([0.0, 0.0, -1.0])
    target_dir_y = np.array([0.0, 1.0, 0.0])
    jacp = np.zeros((3, model.nv))
    jacr = np.zeros((3, model.nv))
    arm_dofs = idx.qvel[:6]
    best = (seeds[0], 999.0, 999.0)
    for seed in seeds:
        q = seed.copy()
        pos_err = 999.0
        rot_err = 999.0
        for _ in range(iters):
            idx.set_motor_positions(data, q)
            mujoco.mj_forward(model, data)
            p = data.site_xpos[tcp_sid]
            R = data.site_xmat[tcp_sid].reshape(3, 3)
            ep = target_tcp - p
            er = 0.5 * (np.cross(R[:, 0], target_dir_x) + np.cross(R[:, 1], target_dir_y))
            pos_err = float(np.linalg.norm(ep))
            rot_err = float(np.linalg.norm(er))
            if pos_err < 1e-4 and rot_err < 2e-3:
                break
            mujoco.mj_jacSite(model, data, jacp, jacr, tcp_sid)
            J = np.vstack([jacp[:, arm_dofs], jacr[:, arm_dofs]])
            dq = J.T @ np.linalg.solve(J @ J.T + 1e-3 * np.eye(6), np.concatenate([ep, er]))
            q[:6] = np.clip(
                q[:6] + 0.5 * dq,
                JOINT_LIMITS_RAD[:, 0],
                JOINT_LIMITS_RAD[:, 1],
            )
        if pos_err < best[1]:
            best = (q.copy(), pos_err, rot_err)
        if pos_err < 1e-4 and rot_err < 2e-3:
            break
    q, pos_err, rot_err = best
    idx.set_motor_positions(data, q)
    mujoco.mj_forward(model, data)
    return q, pos_err, rot_err


def study_1_spacing_and_seal_window():
    print("=== STUDY 1: Cup Spacing (mm) x Landing Offset dx (mm) & XY Tolerance ===")
    print(f"{'spacing_mm':>10} | {'valid_dx_mm':>18} | {'best_dx':>7} | {'xy_tol_mm (min radius)':>22}")
    print("-" * 68)
    for sp_mm in (32.0, 36.4, 40.0, 44.0, 48.0):
        td, model, data, idx, ps, _ = _build_pack_model(sp_mm / 1000.0, 0.035, -1.0)
        try:
            valid_dx = []
            best_dx = None
            best_tol = -1.0
            for dx_mm in range(10, 27):
                ps.reset(data)
                target = np.array([TRAY_A_XY[0] + dx_mm / 1000.0, TRAY_A_XY[1], PICK_Z_M])
                q, perr, rerr = _solve_ik(model, data, idx, target)
                if perr > 0.001 or rerr > 0.02:
                    continue
                io = ps.set_io({"vacuum": True}, data)
                if io["vacuum_engaged"]:
                    valid_dx.append(dx_mm)
                    # Measure radial XY tolerance around this (dx, 0) in 1 mm steps across 8 directions
                    tol_mm = 0.0
                    for r_mm in (1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0, 8.0):
                        all_ok = True
                        for ang in np.linspace(0, 2 * math.pi, 8, endpoint=False):
                            ps.reset(data)
                            t2 = np.array([
                                TRAY_A_XY[0] + (dx_mm + r_mm * math.cos(ang)) / 1000.0,
                                TRAY_A_XY[1] + (r_mm * math.sin(ang)) / 1000.0,
                                PICK_Z_M,
                            ])
                            _solve_ik(model, data, idx, t2, q_init=q, iters=80)
                            io2 = ps.set_io({"vacuum": True}, data)
                            if not io2["vacuum_engaged"]:
                                all_ok = False
                                break
                        if all_ok:
                            tol_mm = r_mm
                        else:
                            break
                    if tol_mm > best_tol:
                        best_tol = tol_mm
                        best_dx = dx_mm
            rng_s = f"{min(valid_dx)}..{max(valid_dx)} ({len(valid_dx)})" if valid_dx else "NONE"
            best_s = f"{best_dx} mm" if best_dx is not None else "N/A"
            tol_s = f"+/- {best_tol:.0f} mm" if best_dx is not None else "0 mm"
            print(f"{sp_mm:10.1f} | {rng_s:>18} | {best_s:>7} | {tol_s:>22}")
        finally:
            td.cleanup()


def study_2_protrusion_and_orientation():
    print("\n=== STUDY 2: Protrusion L_protrude x Mounting Orientation (z=-6.5 vs +6.5 mm) ===")
    print(
        f"{'L_prot':>6} | {'tcp_x':>6} | {'z_mm':>5} | {'IK_ok':>5} | "
        f"{'min_jlim_deg':>12} | {'max_tau_J2/3/5':>16} | {'rail_clr_mm':>11} | {'cam_block_y_px':>14}"
    )
    print("-" * 102)
    # Precompute camera projection intrinsics (640x360, v8 mount at DEFAULT_OFFSET_M)
    fx = 180.0 / math.tan(math.radians(VFOV_DEG / 2.0))
    cx, cy = 320.0, 180.0
    cam_pos_end = np.array(DEFAULT_OFFSET_M)
    # Compute camera rotation in end_link at rest pose
    base_model = load_model()
    R_end_cam = mount_rotation(base_model, CameraMount())

    for l_mm in (20.0, 25.0, 30.0, 35.0, 40.0, 45.0, 55.0):
        for z_sign in (-1.0, +1.0):
            td, model, data, idx, ps, _ = _build_pack_model(
                CARRIAGE_CLOSED_SPACING_M, l_mm / 1000.0, z_sign
            )
            try:
                ps.reset(data)
                waypoints = [
                    np.array([TRAY_A_XY[0] + 0.017, TRAY_A_XY[1], CLEAR_Z_M]),
                    np.array([TRAY_A_XY[0] + 0.017, TRAY_A_XY[1], PRE_PIN_Z_M]),
                    np.array([TRAY_A_XY[0] + 0.017, TRAY_A_XY[1], PICK_Z_M]),
                    np.array([TRAY_B_XY[0] + 0.017, TRAY_B_XY[1], CLEAR_Z_M]),
                    np.array([TRAY_B_XY[0] + 0.017, TRAY_B_XY[1], PRE_PIN_Z_M]),
                    np.array([TRAY_B_XY[0] + 0.017, TRAY_B_XY[1], PICK_Z_M]),
                ]
                all_ok = True
                min_margin_deg = 999.0
                max_tau = np.zeros(3)  # J2, J3, J5
                min_rail_z = 999.0
                q_prev = None
                rail_gid = model.geom("suction_rail_frame").id
                for wp in waypoints:
                    q, perr, rerr = _solve_ik(model, data, idx, wp, q_init=q_prev)
                    q_prev = q
                    if perr > 0.001 or rerr > 0.02:
                        all_ok = False
                    m_lo = np.degrees(q[:6] - JOINT_LIMITS_RAD[:, 0])
                    m_hi = np.degrees(JOINT_LIMITS_RAD[:, 1] - q[:6])
                    min_margin_deg = min(min_margin_deg, float(np.min(np.minimum(m_lo, m_hi))))
                    data.qvel[:] = 0.0
                    data.qacc[:] = 0.0
                    mujoco.mj_inverse(model, data)
                    tau = np.abs(data.qfrc_inverse[idx.qvel[:6]])
                    max_tau = np.maximum(max_tau, np.array([tau[1], tau[2], tau[4]]))
                    rail_z = float(data.geom_xpos[rail_gid][2]) - 0.016
                    min_rail_z = min(min_rail_z, rail_z)

                # Project front clamp top/bottom edge (closest to camera +z) into wrist camera 640x360 image
                clamp_top_z = z_sign * BRACKET_Z_ECCENTRICITY_M + 0.00785
                p_end = np.array([BRACKET_FRONT_X_M, 0.0, clamp_top_z])
                p_cam = R_end_cam.T @ (p_end - cam_pos_end)
                v_px = cy + fx * (p_cam[1] / max(p_cam[2], 1e-4))
                # Distance in pixels from image center (180) to clamp edge (larger = less occlusion of center)
                tcp_x_mm = (BRACKET_FRONT_X_M + l_mm / 1000.0) * 1000.0
                tau_s = f"{max_tau[0]:.2f}/{max_tau[1]:.2f}/{max_tau[2]:.2f}"
                print(
                    f"{l_mm:5.0f}m | {tcp_x_mm:5.1f}m | {z_sign*6.5:+5.1f} | "
                    f"{'YES' if all_ok else 'NO':>5} | {min_margin_deg:11.1f}° | "
                    f"{tau_s:>16} | {(min_rail_z - 0.020)*1000:9.1f}mm | v={v_px:5.1f}px (c=180)"
                )
            finally:
                td.cleanup()


def study_3_pin_insertion_physics():
    print("\n=== STUDY 3: Pin Extraction & Re-Insertion Margin (Ø11 mm pin / Ø15 mm PCB bore) ===")
    # Kinematic arc sag check: when moving joint-interpolated from above -> pick directly vs via pre_pin
    td, model, data, idx, ps, _ = _build_pack_model(CARRIAGE_CLOSED_SPACING_M, 0.035, -1.0)
    try:
        ps.reset(data)
        q_above, _, _ = _solve_ik(model, data, idx, np.array([TRAY_A_XY[0] + 0.017, TRAY_A_XY[1], CLEAR_Z_M]))
        q_pick, _, _ = _solve_ik(model, data, idx, np.array([TRAY_A_XY[0] + 0.017, TRAY_A_XY[1], PICK_Z_M]), q_init=q_above)
        tcp_sid = model.site("tcp").id
        print(f"{'transition':>24} | {'max_xy_arc_dev_mm':>17} | {'vs_2.0mm_pin_clearance':>22}")
        print("-" * 70)
        # Direct jump above -> pick
        max_dev = 0.0
        for a in np.linspace(0.0, 1.0, 41):
            q = (1 - a) * q_above + a * q_pick
            idx.set_motor_positions(data, q)
            mujoco.mj_forward(model, data)
            p = data.site_xpos[tcp_sid]
            if p[2] <= 0.022:
                dev = math.hypot(p[0] - (TRAY_A_XY[0] + 0.017), p[1] - TRAY_A_XY[1]) * 1000.0
                max_dev = max(max_dev, dev)
        print(f"{'DIRECT 75mm -> 6.5mm':>24} | {max_dev:15.2f}mm | {'JAM RISK' if max_dev > 1.2 else 'OK':>22}")

        for pre_mm in (22, 24, 26, 28, 32):
            q_pre, _, _ = _solve_ik(
                model, data, idx, np.array([TRAY_A_XY[0] + 0.017, TRAY_A_XY[1], pre_mm / 1000.0]), q_init=q_above
            )
            max_dev = 0.0
            for a in np.linspace(0.0, 1.0, 41):
                q = (1 - a) * q_pre + a * q_pick
                idx.set_motor_positions(data, q)
                mujoco.mj_forward(model, data)
                p = data.site_xpos[tcp_sid]
                if p[2] <= 0.022:
                    dev = math.hypot(p[0] - (TRAY_A_XY[0] + 0.017), p[1] - TRAY_A_XY[1]) * 1000.0
                    max_dev = max(max_dev, dev)
            status = "SAFE (margin > 1.5mm)" if max_dev < 0.5 else ("MARGINAL" if max_dev < 1.2 else "JAM RISK")
            print(f"{f'pre_pin {pre_mm}mm -> 6.5mm':>24} | {max_dev:15.2f}mm | {status:>22}")
    finally:
        td.cleanup()


def study_4_mass_delta_estimate():
    print("\n=== STUDY 4: Theoretical Mass Delta Estimate for armd.dynamics ===")
    # Single printed bracket geometry from STEP:
    # Flange: 26 x 38.4 x 6 mm (~5.99 cm3) minus 4x M3 holes (~0.3 cm3) = 5.7 cm3
    # Spine: 71 x 18 x 4 mm = 5.11 cm3 + gusset (~0.5 cm3)
    # Rear clamp (OD11/ID5 x 8mm = 0.60 cm3) + Front clamp (OD15.7/ID9.7 x 10mm = 1.20 cm3)
    vol_one_cm3 = 5.7 + 5.6 + 1.8  # ~13.1 cm3 solid; at 35% infill + 4 perimeters ~ 7.5-10 cm3 -> ~9-12 g PLA
    print("Stock removed B601-DM jaw fingers (2x):         60.0 g (30 g each @ x = -35 mm)")
    print(f"2x Printed STEP brackets (PLA 1.24 g/cm3):      ~18 - 28 g (solid ~32 g, 40% infill ~20 g)")
    print("2x M10 spring vacuum buffers + Ø14 cups + M3:   ~45 - 65 g (typical 22-32 g per buffer+cup)")
    print("=> Estimated total dual-sucker assembly mass:   ~65 - 95 g")
    print("=> Estimated armd.dynamics.mass_delta_kg:       +0.005 .. +0.035 kg (well within B601-DM bounds)")


if __name__ == "__main__":
    study_1_spacing_and_seal_window()
    study_2_protrusion_and_orientation()
    study_3_pin_insertion_physics()
    study_4_mass_delta_estimate()
