# Suction End-Effector (`Electronic-Sucker`) Integration Design & Test Plan

本文定义 `rebot-armd` 接入非关节型真空吸盘末端执行器（以双区 `Electronic-Sucker` 固件 v3.1.x 为参考实现，适配 `reBot B601-DM` + `v8_tilt38` 腕部 `reCamera`）的硬件几何契约、安全联锁、实机标定流程、自动视觉吸附/放置算法，以及可复跑的分层测试矩阵。

---

## 1. 硬件坐标系与物理约束

以 `reBot B601-DM` 的 `end_link` 坐标系为基准（与 `src/tool.rs`、`src/place.rs`、`src/mjcf_compose.rs` 一致）：

- **工具指向轴（垂直于法兰盘向外）**：`end_link` 的 **`+X` 轴**。吸盘垂直于法兰盘向外伸出，等效双吸中点 `tcp_offset` 的主延伸量位于 `tcp_offset[0]`（`+X` 方向）。
- **双吸盘几何（中心距 `40 mm`、中间存在 `22 mm` 悬空死区）**：
  - 两个吸盘嘴分布在垂直于 `+X` 轴的 `Y-Z` 平面内，中心距 $d = 0.040\text{ m}$；设单颗波纹吸盘唇口有效直径 $D_{\text{cup}} = 0.018\text{ m}$、安全密封边余量 $m_{\text{seal}} = 0.004\text{ m}$。
  - **关键物理事实**：沿双吸连线方向，`Z1` 覆盖 `[-29, -11] mm`，`Z2` 覆盖 `[+11, +29] mm`，**等效中心 `[-11, +11] mm`（22 mm）完全悬空**。对未知尺寸或未知方向的小/窄物体盲目采用“双吸居中”必漏气。
  - **等效双吸 TCP 与单区偏置**：
    - `tcp_offset` 标定为双吸盘唇口连线的几何中点（只需标定 1 个点）；
    - 单区相对双吸中点的偏移在 `GraspSetup.suction.zone_offset_end_m` 中参数化（例如沿 `Y` 轴排布为 `Z1 = [0, -0.02, 0]`、`Z2 = [0, +0.02, 0]`；沿 `Z` 轴排布为 `[0, 0, ±0.02]`），由此推算单区吸嘴精确位置与双唇口碰撞检查点 `tcp_offset + zone_offset_end_m[i]`。
- **双吸 vs 单吸最小几何门槛**：
  - 双吸最小覆盖跨度：$L_{\min,\text{dual}} = d + D_{\text{cup}} + 2 m_{\text{seal}} = 0.066\text{ m}$（`6.6 cm`）。
  - 单吸最小覆盖宽度：$W_{\min,\text{single}} = D_{\text{cup}} + 2 m_{\text{seal}} = 0.026\text{ m}$（`2.6 cm`）。
- **硬件与感知前提**：
  - 第 7 关节达妙电机（J7）保留在 CAN 总线上，但在 `active_tool.kind == "suction"` 下不参与抓取，且 Executor 与 Legacy 路径的 `Home` / `Park` 全部冻结 J7 为当前角度。
  - 吸盘前端配波纹管/弹簧缓冲器（安全压缩行程 $\ge 5\text{--}10\text{ mm}$），配合 50 Hz J2/J3 `ContactGuard` 吸收视觉 Z 轴测距误差。
  - 腕部相机支架默认为 `v8_tilt38`（`kits/recamera-b601dm/calibration/camera_mounts.json` 中 `tilt_deg = -38.0`），同时兼容 `v5`（`tilt_deg = 0.0`）。
  - 在未安装 I2C 负压传感器时（固件 `sensor.present == false`），`vacuum` 为开环泵输出，`vacuum_engaged` 严格保持 `None`。

---

## 2. 总体架构与安全不变量

```mermaid
flowchart LR
  UI["Cockpit (Simple / Expert) & Agent/MCP"] -->|WS Lease| API["axum API & ws::tool_io"]
  API -->|engage / release / takeover| RT["ToolIoRuntime (Off-RT Tokio)"]
  UI -->|E-Stop / Retention / No-Lease Escape| ESC["/api/v1/tool/io/release (State-Gated)"]
  ESC --> RT
  SUP["ArmSupervisor StateHub + estop_state + lease_generation"] -->|20 Hz Lossless Level Read| SAFETY["ToolIoSafetyInterlock"]
  SAFETY --> RT
  GRASP["grasp::orchestrator & place.rs (SuctionTool)"] -->|engage / release_and_wait_vent| RT
  RT -->|ws://10.8.0.137/ws?role=control| HW["Electronic-Sucker v3.1.1"]
  RT -.->|OOB Raw TcpStream POST /api/v1/stop| HW
```

### 不可违背的 6 条硬不变量

1. **RT 与 WASM 隔离**：`src/tool_io/` 与所有网络/异步任务严禁进入 `armd-control` 50 Hz 实时线程，并以 `#[cfg(not(target_arch = "wasm32"))]` 隔离，保证 `armd.wasm` 正常构建。
2. **`v1:` 摘要契约锁死**：`src/tool.rs` 对 `kind == "suction"` 禁用 `gripper_policy` 但保留 `candidate.grasp`；传入 `canonical_tool_payload_json_f64` 的 `gripper_policy`、`max_grasp_width_um`、`grasp_height_um`、`edge_to_low_um` 必须持续为 `null`，不改变跨仓 `v1:<sha256>` 算法。
3. **不乱编 `armd.dynamics`**：`ToolDynamics::is_qualified` 检验的是相对原厂平行夹爪手指的差值（`|mass_delta_kg| <= 0.15`, `|com_moment_delta_nm| <= 0.05`）。实机称重前 `tool.json` 中省略 `armd.dynamics`（`dynamics_qualified = false`，重力补偿门禁正常拦截，不影响位置模式自动吸附）。
4. **有界保压与防越权**：
   - E-Stop / Fault 持吸进入 `30 s` `BoundedRetention`（对齐 `ActiveToolSafeOutput::BoundedRetention`），禁止半空断泵抛物；
   - 免租约 `/api/v1/tool/io/release` 仅在 `is_estop_or_fault() || is_retention_active() || !lease_active` 放行，正常持租约搬运期间外部匿名请求返回 `409 LEASE_REQUIRED`；
   - 租约超时泊车（`watchdog_park`）与持租约收纳卸力（`was_torqued: true -> false` 下降沿）均在停稳卸力后执行 `release_and_wait_vent`，同时不影响未上力矩时的桌面空测抽气。
5. **破真空时序铁律**：`drop(vent_ms)` 的 WS ACK 仅 ~2 ms，物理进气破真空持续 `vent_ms`（默认 `800 ms`）。`ParkRelease`、`SIGTERM` 及 `place` 退刀前必须等足 `vent_ms`，且**严禁在成功的 `release` 后补发 `emergency_cut`（`stop` 会立刻关死放气阀导致残余负压）**。
6. **固件帧纪律与防互抢**：所有发往 `Electronic-Sucker` 的帧为单层扁平整数 JSON（禁 float、≤ 255 字节），容忍无 `"id"` 错误帧 FIFO 失败；运行中收到 `control_preempted` 绝不自动 `&force=1` 互抢；建连遇 `control_busy` 以无 force 低频重试自愈；持吸断线的单次 `&force=1` 凭证（15 s TTL）仅在 TCP 建连成功进入握手后消费。

---

## 3. 实机几何标定与上线验收（Stage 3）

目标：标定出双吸盘中点 `tcp_offset`、刚性支架/气嘴检查点 `armd.extra_check_points_end_m`、以及实机柔顺下压参数，并解除 `commissioning_required` 门禁。

### 3.1 全秩 3D Pivot `tcp_offset` 标定（禁止纯转 J6）

- **为何不能纯转 J6**：工具指向轴是 `end_link` 的 `+X` 轴。工具垂直朝下仅绕 J6 旋转时，$P_{\text{ref}} = p_i + R_i t_{\text{tcp}}$ 沿轴向分量线性相关（系数恒为 `0`），方程组秩亏，无法解出吸盘轴向长度 `tcp_offset[0]`。
- **全秩 Pivot 标定流程**：
  1. 在桌面放固定小参考点 $P_{\text{ref}}$（如 4×3 ArUco 标定板角点或 `+` 记号，无需开泵、无需工件）。
  2. 切换驾驶舱至 **Expert 模式**（使用 J1–J6 点动微调；未确认 commissioning 时限速 `<= 0.2`）。
  3. 采集 $N \ge 5$ 组机械臂 `end_link` FK 位姿 $(p_i, R_i)$（来自 `GET /api/v1/observation`）：使**双吸盘中点**分别在以下倾角下轻触/对准同一参考点 $P_{\text{ref}}$：
     - 姿态 1：垂直朝下（`pitch = 0°`）；
     - 姿态 2–5：J4/J5 倾斜锥角 $\ge 20^\circ$（前倾、后仰、左倾、右倾）并叠加不同 J6 旋转角（如 `0° / 90° / -90° / 180°`）。
  4. 求解超定线性最小二乘方程（6 未知数：$t_{\text{tcp}} \in \mathbb{R}^3$ 与 $P_{\text{ref}} \in \mathbb{R}^3$）：
     $$
     \begin{bmatrix} R_i & -I_3 \end{bmatrix}
     \begin{bmatrix} t_{\text{tcp}} \\ P_{\text{ref}} \end{bmatrix}
     = -p_i, \quad i = 1 \dots N
     $$
  5. **质量门禁**：
     - 系数矩阵最小奇异值 $\sigma_{\min} > 0.25$（拦截秩亏姿态组）；
     - 重投影残差 RMS $\le 2.5\text{ mm}$，最大单点残差 $\le 4.0\text{ mm}$；
     - `tcp_offset[0]`（`+X`）与实测法兰到唇口轴向长度偏差 $\le 5\text{ mm}$。
- **有 CAD 图纸时的快捷路径**：先将 CAD 理论 `[dx, dy, dz]` 写入 `tool.json`，跳过手工 Pivot，直接执行 3.2 节 Commissioning 与悬停对点微调。

### 3.2 配置写回、Commissioning 解锁与 ArUco 悬停验收

1. **更新工具包 [kits/recamera-b601dm/tools/electronic-sucker/tool.json](file:///home/spencer/Projects/rebot-armd/kits/recamera-b601dm/tools/electronic-sucker/tool.json)**：
   - 写入精标后的 `tcp_offset`（双吸中点）；
   - 在 `armd.extra_check_points_end_m` 中写入**吸盘刚性支架与金属气嘴根部**的外轮廓角点（位于波纹管唇口后方 $\ge 10\text{ mm}$ 的刚性平面），确保刚性件永久受 `table_z_m + 5 mm` 与 `floor_z_m` 保护；
   - 如需重力补偿拖动示教，须按整套腕部吸盘组件减去原厂夹爪手指的实际称重差值核对 `|mass_delta_kg| <= 0.15` 与 `|com_moment_delta_nm| <= 0.05` 后再填 `armd.dynamics`，否则省略。
2. **重启 `armd` 并解除 Commissioning 锁**：
   - `tcp_offset` 变化会更新 `config_digest`，使 `commissioning_required = true`（拦截 `grasp` / `place` / `measure_multiview`）；
   - 读取 `GET /api/v1/tool/commissioning` 后调用 `POST /api/v1/tool/commissioning/confirm` 解锁。
3. **ArUco 标定板悬停验收与 `table_z_m` 获取（适配 `verify.js` 真实契约）**：
   - 现有 `src/api/cockpit/panels/calibration/verify.js:160-164` 强制执行 `cwvGripCheck()`（要求二指夹爪闭合）并读取 `CWV.tool.tip_cam_m`（4 圆点平面贴纸产物），且 `calib_wizard.js:1745` 要求 `edgeToLow != null` 才产出 `hover` 源 `table_z_m`。因此吸盘验收明确采用以下两条合规路径之一：
     - **标准路径（推荐，补齐 `verify.js` 吸盘分支）**：当 `active_tool.kind == "suction"` 时，`verify.js` 跳过 `cwvGripCheck()`，直接以已标定手眼矩阵 $X$ 和工具配置 `tcp_offset` 合成等效 `tip_cam_m = X^{-1} · tcp_offset`、`edgeToLow = 0`、`physicalContactEnd = tcp_offset`，完整复用 `calib_hover` 在 4×3 ArUco 标定板角点执行自动悬停验收与 `table_z_m` 标定；
     - **免改向导路径**：直接复用手眼标定已产出的 `table_z_source: "camera"`，通过 `move_to` 依次悬停在 4×3 ArUco 标定板 4 个角点正上方，在 `camera_down` 画面中核验 XY 误差 $\le 3\text{ mm}$。
4. **柔顺下压参数实测**：
   - 在桌面放一块平整薄板（如 PCB），通过 Expert 面板热调 `GraspSetup.suction` 参数测试 5 次“双吸 → 慢速下压 → 抬起 → 破真空释放”，结合 `observation.residual_torques[1..=2]` 定出 `contact_stop_nm` 与 `compress_m`。

---

## 4. `SuctionTool` 自动视觉抓取与放置设计（Stage 4）

### 4.1 准入抽象与能力矩阵（Legacy + Executor 双路径对称）

在 `src/grasp/planning.rs`（`prepare` & `prepare_from_env_parts`）和 `src/place.rs`（`prepare` & `prepare_from_snapshot`）中，将末端准入从 `gripper_policy.is_some()` 抽象为统一枚举：

```rust
pub enum GraspEffector {
    JawGripper {
        policy: GripperPolicy,
        open_rad: f32,
    },
    SuctionTool {
        runtime: Arc<ToolIoRuntime>,
        spec: SuctionGraspSpec,
    },
}
```

- **Fail-Closed 准入规则**：
  1. `commissioning_required == true` → 拒绝 `COMMISSIONING_REQUIRED`；
  2. `active_tool.kind == "suction"` 时：
     - 必须满足 `supervisor.tool_io().is_some()` 且 `rt.observation().link == "ready"`；否则准入期立刻拒绝 `TOOL_IO_NOT_READY`；
     - 请求 `strategy: "adaptive"` → 拒绝 `UNSUPPORTED("adaptive strategy is jaw-only; use default top-down strategy for suction")`；
     - `Capabilities.grasp`、`grasp_tasks`、`place`、`measure_multiview` 在 `active_tool.kind == "suction" && supervisor.tool_io().is_some()` 时置为 `true`（与 `capabilities.tool_io` 一致）。

### 4.2 配置单一事实源：`GraspSetup.suction`

`SuctionGraspSpec` **唯一存放于 `GraspSetup.suction: Option<SuctionGraspSpec>`**，通过既有 `/api/v1/grasp/setup` 持久化与热更新：
- 调整 `compress_m`、`dwell_ms`、`contact_stop_nm` 等工艺参数**无需重启 `armd`**；
- **绝不触碰 `tool.json` 与 `v1:` 摘要**，不会重新触发 `commissioning_required`。

| 字段 | 默认值 | 含义与约束 |
|---|---|---|
| `cup_spacing_m` | `0.040` | 双吸盘中心距（m） |
| `cup_diameter_m` | `0.018` | 单吸盘唇口有效直径（m） |
| `seal_margin_m` | `0.004` | 密封边余量（m） |
| `zone_offset_end_m` | `[[0.0, -0.02, 0.0], [0.0, 0.02, 0.0]]` | Z1 / Z2 相对双吸中点在 `end_link` 下的偏置（m） |
| `pre_pick_ms` | `150` | 下降前提前开泵建压时间（ms） |
| `compress_m` | `0.004` | 相对测得上表面 `z_surface` 的目标波纹管压缩量（m） |
| `max_bellows_overtravel_m` | `0.005` | 柔性唇口相对 `table_z_m` 与 `floor_z_m` 的最大允许下压行程（m，必须 ≤ 波纹管物理安全行程） |
| `dwell_ms` | `250` | 下压到位/触停后的建压稳压时间（ms） |
| `vent_ms` | `800` | 释放时的物理破真空放气脉冲时长（ms） |
| `contact_stop_nm` | `1.5` | J2/J3 `ContactGuard` 柔顺触停残差阈值（N·m，优先取 `GraspSetup.descend_contact_stop_nm`） |
| `verify_mode` | `"sensor_or_visual"` | 吸附复检模式：`"sensor_or_visual" \| "open_loop"` |
| `verify_fov_margin_norm` | `0.08` | 反投影点必须在归一化画面 `[0.08..0.92]` 安全视锥内才允许参与桌面清空判定 |

### 4.3 刚柔分层包络与 `floor_z_m` 协同（仅限垂直 `Descend` / `Place` 末段豁免）

1. **非垂直阶段（`Approach` / `Shift` / `Transition` / `AlignJ6` / `Lift` / `Retreat`）**：
   - **严禁剔除吸盘唇口！** 完整包络包含刚性件 + 相机 8 角点 + **双吸盘两颗唇口点（`tcp_offset + zone_offset_end_m[0/1]`）**，全部严守 `table_z_m + TABLE_CLEARANCE_M`（`+5 mm`）与 `WorkspacePolicy.floor_z_m`，确保 `v8_tilt38` 做 `38°` 俯仰 `Transition` 翻转时两颗波纹管绝不侧面扫桌。
2. **仅限垂直 `Descend`（抓取下压与 `place.rs` 放置下放末段）**：
   - **上表面高度目标（不乘夹爪半腰系数 `height_grasp_fraction`）**：
     $$
     z_{\text{goal}} = \max\bigl(z_{\text{table}} + h - \text{compress\_m},\; z_{\text{table}} - \text{max\_bellows\_overtravel\_m}\bigr)
     $$
   - **桌面清隙分层（`DescentRules.table`）**：`suction_rigid_envelope` 仅在此垂直段剔除柔性唇口点（`tcp_offset` 与 `tcp_offset + zone_offset_end_m[0/1]`），所有刚性硬件（气嘴根部、支架、`end_link` 原点、相机机身 8 角点）继续严守 `table_z_m + 5 mm`。
   - **全局 `floor_z_m` 分层协同（解决 `rebot-b601dm.json` 默认 `floor_z_m = 0.0` 且 `table_z_m ≈ 0.0` 时薄件被拦问题）**：
     - `model.rs:1961` 将 `tcp_offset` 纳入全局 `workspace.check_points_end_m`。
     - 在受控垂直 `Descend`（抓取）与 `Place` 末段下降规划中，对柔性唇口单点单独应用地板下界 `floor_z_m - max_bellows_overtravel_m`（默认 `-5 mm`）；其余全部刚性点**零妥协严守原 `floor_z_m`**。
     - 实算核验：当 `table_z = 0.0, floor_z = 0.0, h = 0.0016 m`（1.6 mm PCB）、`compress_m = 0.004 m`、`max_bellows_overtravel_m = 0.005 m` 时，$z_{\text{goal}} = -0.0024\text{ m}$，既满足 `-0.0024 >= -0.005` 不被误拦，又有 `4 mm` 波纹管有效压缩；当 `h = 0.0, compress_m = 0.010 m` 时被精确钳位在 `-0.005 m`，`max_bellows_overtravel_m` 切实生效、绝非死参数。
   - **50 Hz `ContactGuard` 强制生效**：J2/J3 力矩残差达到 `contact_stop_nm` 即刻柔顺停机并视作压实完成。

### 4.4 双吸长轴对齐与单区降级决策（防 22 mm 中心死区漏气）

决策函数 `select_suction_plan(obj_len_m, obj_wid_m, theta_long, j6_aligned_long, spec)` 遵循 **Fail-Safe 默认单吸 `Zone(1)`**：

1. **过小拒单**：当已知任一维度且 $\min(L_{\text{obj}}, W_{\text{obj}}) < W_{\min,\text{single}}$（`< 2.6 cm`）→ 返回 `OBJECT_TOO_SMALL_FOR_SUCTION`。
2. **允许双吸 `EndEffectorZone::All`（仅限以下两种严格充分条件）**：
   - **条件 A（各向充足）**：已知尺寸且 $\min(L_{\text{obj}}, W_{\text{obj}}) \ge L_{\min,\text{dual}}$（$\ge 6.6\text{ cm}$，无需依赖方向角）；
   - **条件 B（长轴对齐充足）**：已知尺寸且 $L_{\text{obj}} \ge L_{\min,\text{dual}} \land W_{\text{obj}} \ge W_{\min,\text{single}}$，**并且** $\theta_{\text{long}}$ 置信度达标 **且** J6 已完成长轴对齐（双吸基线 `zone_offset_end_m[1] - zone_offset_end_m[0]` 投影到桌面后平行于 $\theta_{\text{long}}$，取最小转角 $\Delta\text{J6} \in [-\frac{\pi}{2}, +\frac{\pi}{2}]$，与二指夹爪卡短边相差 $90^\circ$）。
   - 满足条件 A 或 B 时：`zone = All`，`xy_offset_end = [0, 0, 0]`。
3. **默认安全降级单吸 `EndEffectorZone::Zone(1)`**：
   - **其余一切合法情况**——包括：**尺寸未知**（无 mask/depth 宽度）、**中等小件**（$2.6\text{ cm} \le L < 6.6\text{ cm}$）、或 **长条物缺可靠方向角 / J6 受限未对齐**——一律降级 `zone = Zone(1)`，在 `PrePick` 前施加单嘴中心偏置补偿：
     $$
     p_{\text{tcp\_goal}} = p_{\text{obj}} - R_{\text{end}} \cdot \text{zone\_offset\_end\_m}[0]
     $$
     使单颗 `18 mm` Z1 吸嘴正压在物体中心，彻底避开 22 mm 中心悬空死区。

### 4.5 `grasp::orchestrator` 吸盘完整状态机与光学闭环复检

```mermaid
stateDiagram-v2
  [*] --> Centring: "camera_down closed-loop visual centring + height"
  Centring --> Transition: "Full envelope (+5mm incl. dual lips) -> look_down"
  Transition --> AlignJ6: "If dual-eligible & reliable theta_long -> align long axis"
  AlignJ6 --> SingleZoneShift: "If Zone(1) -> shift by -R_end * zone_offset_end_m[0] (skip recentre)"
  SingleZoneShift --> PrePick: "rt.engage(zone, Some(0)) + sleep pre_pick_ms"
  PrePick --> DescendGuarded: "Rigid envelope (+5mm) + floor_z-overtravel + ContactGuard J2/J3"
  DescendGuarded --> Dwell: "Hold dwell_ms to build vacuum seal"
  Dwell --> Lift: "Lift to table_z + lift_height_m"
  Lift --> VerifyPose: "v8_tilt38: pitch back to camera_down | v5: +3cm XY shift"
  VerifyPose --> VerifyGrasp: "Sensor gripped OR in-FOV (u_table, v_table) check"
  VerifyGrasp --> HeldSuccess: "Confirmed -> HeldUpdate::Set"
  VerifyGrasp --> AbortVent: "Dropped / Not held"
  DescendGuarded --> AbortVent: "Error or Cancel"
  AbortVent --> [*]: "release_and_wait_vent(zone, vent_ms) + fail"
  HeldSuccess --> [*]
```

#### Post-Lift 吸附确认算法（修正 `v8_tilt38` 视场角几何）

- **光学几何约束**：默认内参 `640×360, fy = 600` 的垂直半视场角仅 $\arctan(180/600) = 16.7^\circ$。`v8_tilt38` 在 `look_down` 姿态垂直抬起 `12 cm` 时，原桌面目标点投影在 `v ≈ 461 px > 360 px`（完全掉出画面底边），绝不能直接原地判“桌面已清空”。
- **两级自动分流**：
  1. **路径 A（硬件负压传感器优先）**：当 `rt.observation().vacuum_engaged` 为 `Some(v)` 时，直接按 `v` 判定 `Held` / `NOT_HOLDING`（跳过视觉复检动作，最快节拍）。
  2. **路径 B（当前无传感器，视野内桌面反投影复检）**：
     - 若 `verify_mode == "open_loop"`：跳过视觉复检直接判 `Held`（仅用于无检测纹理调试）；
     - 否则先按 `camera_mount.tilt_deg` 摆到可观测复检姿态：
       - **`|tilt_deg| >= 20°`（`v8_tilt38` `-38°`）**：`Lift` 到位后切回 **`camera_down` 姿态**（手腕回调 ~38° 使光轴重新对准 `P_obj,table`；若掉在桌上，目标必落在画面中央 `(320, 180)` 附近且处于 ~25 cm 最佳 YOLO 距离；若吸牢在嘴上，物体随手腕仰起移出桌面中心）；
       - **`|tilt_deg| < 20°`（`v5` `0°`）**：`Lift` 到位后附加受工作空间约束的 `3 cm` 水平微移拉开视差。
     - **强视锥门禁**：计算 `(u_table, v_table) = cam.project(verify_pose, P_obj_table)`，**必须先验证 `(u_table / W, v_table / H) ∈ [0.08..0.92]²`**；若反投影点不在画面安全视锥内，严禁输出假阳性 `Held`，显式记录 `VERIFY_OUT_OF_FOV` 并按策略回退或告警。
     - **判决**：在安全视锥内的 `(u_table, v_table)` 附近检出原标签目标 → **确凿 `DROPPED`**，立刻 `release_and_wait_vent(zone, vent_ms)` 后报错；反投影区清晰可见且无原目标 → 判 **`Held`**。
- **异常/取消清理保证**：从 `PrePick` 调用 `engage` 起，后续阶段若因取消、限位或超时失败，退出前非 E-Stop 路径必须执行 `release_and_wait_vent(zone, vent_ms)` 避免空抽。

### 4.6 `place.rs` 吸盘放置分支（含薄件包络协同）

- **路径规划与包络**：
  - `approach` 与 `retreat` 阶段保持完整包络（含双吸盘唇口点）严守 `table_z_m + 5 mm` 与 `floor_z_m`；
  - 末段垂直 `descend` 到放置高度时，与 4.3 节对称应用刚柔分层包络（刚性件守 `table_z_m + 5 mm` 与 `floor_z_m`，柔性唇口单点受 `max_bellows_overtravel_m` + J2/J3 `ContactGuard` 保护），确保将 `1.6 mm` 薄 PCB 放回 `table_z_m` 桌面不报 `WORKSPACE_VIOLATION`。
- **释放时序（`src/place.rs:646`）**：
  - `SuctionTool` 在 `req.release == true` 时进入 `phase("release", 0.75)`，调用 `release_and_wait_vent(rt.handle().as_ref(), zone, vent_ms).await`（确认 `drop` 下发并**等足 `vent_ms = 800 ms` 物理放气完成，严禁后跟 `emergency_cut`**），再执行 `retreat` 抬臂并置 `HeldUpdate::Clear`。

---

## 5. 分层测试用例矩阵与复跑命令

### 5.1 单元测试（纯数学与状态机，无 I/O，目标 `< 0.1 s`）

| ID | 目标模块 | 测试用例 | 关键断言 |
|---|---|---|---|
| `U-01` | `src/grasp/geometry.rs` | `suction_envelope_full_vs_vertical_descend_rigid` | ① 非垂直阶段（`Transition`）保留双唇口点 `tcp_offset ± zone_offset`，38° 倾翻时若唇口低于 `+5 mm` 必须拦截；② 垂直 `Descend` 的 `suction_rigid_envelope` 仅豁免唇口点，薄 PCB（`h = 0.0016 m, table_z = 0.0, floor_z = 0.0, compress = 0.004 m`）放行至 `-0.0024 m`，但刚性气嘴根部 `< +5 mm` 依然拦截 |
| `U-02` | `src/grasp/suction.rs` | `suction_descend_z_targets_top_surface_and_clamps_overtravel` | ① 盒高 `0.060 m` 时 `z_goal = table_z + 0.056`（非半高 `0.030`）；② 薄 PCB `0.0016 m` 得 `table_z - 0.0024`；③ `h = 0.0, compress = 0.010 m` 被 `max_bellows_overtravel_m = 0.005 m` 精确钳位在 `table_z - 0.005` |
| `U-03` | `src/grasp/suction.rs` | `select_suction_plan_avoids_22mm_dead_zone` | ① `0.080 × 0.080 m`（无角度）→ `All`；② `0.080 × 0.030 m` + 可靠 $\theta_{\text{long}}$ + J6 已对齐 → `All` 平行长边；③ `0.080 × 0.030 m` 但无可靠角度/J6 未对齐 → 降级 `Zone(1)` + `20 mm` 偏置；④ 尺寸未知 → 降级 `Zone(1)` + `20 mm` 偏置；⑤ `0.045 × 0.035 m` → `Zone(1)` + `20 mm` 偏置；⑥ `0.015 × 0.015 m` → `OBJECT_TOO_SMALL_FOR_SUCTION` |
| `U-04` | `src/grasp/suction.rs` | `pivot_tcp_solver_full_rank_vs_rank_deficient_j6_only` | ① 5 组多倾角（锥角 $\ge 20^\circ$）合成数据精确还原 `tcp_offset = [0.095, 0.002, -0.005]`（RMS $< 10^{-6}\text{ m}$）；② 纯绕 J6 旋转的 5 组数据被 $\sigma_{\min} < 0.25$ 门禁拒绝 |
| `U-05` | `src/grasp/suction.rs` | `eye_in_hand_verify_fov_guard_and_camera_down_recheck` | ① `v8_tilt38` 在 `look_down` 下 `(u_table, v_table)` 落到 `v = 461 > 360`（视锥外）→ 严格拒绝假阳性 `Held`；② 切回 `camera_down` 后 `(u_table, v_table)` 落入画面中心 `[0.08..0.92]²`：中心检出原目标判 `DROPPED`，清空判 `Held`；③ `v5` `0°` 支架要求附加 `3 cm` 水平微移 |
| `U-06` | `src/tool.rs` | `suction_v1_digest_unchanged_with_grasp_preserved` | `suction` 保留 `GraspSetup` 且 `canonical_json` 字节级与 `v1` 契约一致 |

### 5.2 协议、安全联锁与驾驶舱回归测试（已有自动化套件）

复跑命令：
```bash
cargo test --lib tool_io
cargo test --lib tool::tests
cargo test --lib api::routes
cargo test --lib api::ws::dispatch
cargo test --bin armd cli_tool_url
cargo test --test test_tool_info_cli
cargo test --test test_tool_io_stage2
cargo test --test test_cockpit_assembly
```

覆盖矩阵：
- `I-01`（`src/tool_io/electronic_sucker.rs`）：`welcome(role=control)` + `state` 握手、整数扁平帧（≤255B 无 float）、空闲不喂狗、抽气每 2 s 喂狗；
- `I-02`（`src/tool_io/electronic_sucker.rs`）：`control_preempted` 禁止自动互抢 + 显式 `takeover(&force=1)`；空闲闪断遇 `control_busy` 无 force 自动自愈；持吸闪断跨 `503`/超时保留 15 s force 凭证；
- `I-03`（`src/tool_io/electronic_sucker.rs`）：无 `"id"` `invalid_json` 错误帧 FIFO 失败不挂死；WS 断连带外原生 `TcpStream` HTTP `POST /api/v1/stop`；
- `I-04`（`src/tool_io/safety.rs`）：E-Stop 持吸 30 s `BoundedRetention` 到期 `release`（禁补 `emergency_cut`）；显式 `explicit_release` 立即破真空；租约超时泊车期间保压、卸力后放气；持租约收纳卸力（`was_torqued` 下降沿）自动放气；未上力矩空测抽气不受影响；
- `I-05`（`tests/test_tool_io_stage2.rs` & `tests/test_cockpit_assembly.rs`）：活跃租约下匿名 `POST /api/v1/tool/io/release` 返回 `409 LEASE_REQUIRED`；E-Stop 下返回 `200 OK`；Executor & Legacy `Home`/`Park` 冻结 J7；Simple + Expert 双吸盘驾驶舱组装校验。

### 5.3 端到端自动吸附/放置集成测试（`tests/test_suction_grasp_place.rs`）

| ID | 测试用例 | 验证链路 |
|---|---|---|
| `E-01` | `suction_grasp_fails_closed_when_uncommissioned_or_not_ready_or_adaptive` | ① 未 `commissioning/confirm` 拒 `COMMISSIONING_REQUIRED`；② 吸盘 `Disconnected`/`Preempted` 准入期拒 `TOOL_IO_NOT_READY`；③ `strategy: "adaptive"` 拒 `UNSUPPORTED` |
| `E-02` | `suction_grasp_sequence_camera_down_centring_prepick_contact_guard_lift_recheck` | Mock `DetectionSource` + Mock `EndEffectorIo` + Mock 臂：验证顺序严格为 `Centring(camera_down)` → `Transition(full envelope)` → `AlignJ6` / `SingleZoneShift` → `engage` → `Descend(rigid envelope + ContactGuard)` → `Dwell` → `Lift` → `VerifyPose(camera_down)` → `Held` → `HeldUpdate::Set` |
| `E-03` | `suction_grasp_recheck_detects_dropped_on_table_and_vents` | `camera_down` 复检帧在 `(u_table, v_table)` 仍检出原物体 → 调用 `release_and_wait_vent(zone, 800)`（禁补 `emergency_cut`），返回 `DROPPED` 且不置 `Held` |
| `E-04` | `suction_grasp_abort_mid_descend_cleans_up_pump` | `Descend` 被 cancel / 故障中断 → 退出前停泵放气，不留空抽 |
| `E-05` | `suction_place_thin_object_waits_full_vent_window_before_retreat` | Executor & Legacy 双路径放置 `1.6 mm` 薄件回 `table_z_m`：不报 `WORKSPACE_VIOLATION`，`release(zone, 800)` 后 `retreat` 启动时间晚于 `release` 至少 `vent_ms`，无后续 `emergency_cut`，置 `HeldUpdate::Clear` |

### 5.4 实机 HIL 验收清单（`B601-DM` + `reCamera v8_tilt38` + `10.8.0.137`）

- [ ] **H-01（手控与安全基线）**：`armd` 独占 `10.8.0.137`（外部 `curl POST /api/v1/pick` 返回 `409`）；Expert 模式未上力矩可单独测试双吸 / Z1 / Z2 / 破真空；拍 E-Stop 持吸保压 30 s 不坠物，点「立即破真空释放」立刻进气放物；持租约点「收纳」卸力后自动放气；`Home` / `Park` 全程 J7 纹丝不动。
- [ ] **H-02（标定验收）**：多倾角 Pivot 标定（$\sigma_{\min} > 0.25$，RMS $\le 2.5\text{ mm}$）或 CAD 初值微调写回 `tool.json` 并通过 `commissioning/confirm`，在 4×3 ArUco 标定板 4 角点悬停对准 XY 误差 $\le 3\text{ mm}$。
- [ ] **H-03（全自动吸附/放置验收）**：
  - 平整大件（$\ge 7\text{ cm}$ 盒/PCB）：点框自动双吸搬运放置连续 5 次成功，无 `TORQUE_LIMIT` 或 `WORKSPACE_VIOLATION`；
  - 薄件（PCB $\le 2\text{ mm}$）：刚柔分层包络 + `ContactGuard` 柔顺压合与放回桌面均不撞桌；
  - 窄小件（$3\text{--}5\text{ cm}$）与未知尺寸目标：自动降级单区 Z1 + 20 mm 偏置稳吸；
  - 模拟漏吸（遮挡吸口或移走工件）：`Lift` 后切回 `camera_down` 在中心复检准确识别 `DROPPED` 并放气停泵。
