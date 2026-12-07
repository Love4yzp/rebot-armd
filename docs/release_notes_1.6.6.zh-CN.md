# rebot-teleop / rebot-armd 1.6.6 发布说明

[English](release_notes_1.6.6.md)

面向 Seeed reCamera（SG2002）的 `rebot-armd`，随 `rebot-teleop` 软件包发布。继 1.6.4 之后。1.6.5 没有单独发布，本版本包含 `v1.6.4` 之后的全部改动。

2026-12-05 发布，标签 `v1.6.6`。代码、门禁和发布文件来自 commit `83bd397d`（版本号提交 `9b2fd4cf`）；打标签的提交只多了这份说明。

硬件结果只来自 SO-ARM101。B601-DM（Damiao）在 2026-12-04 和 2026-12-05 不可用，**未在最终构建上测试**；最后一次 B601-DM 测试使用 `1.6.5~dev4`（旧 owner 删除第 1 步与点动改动），见“已测试”。除非某行注明“在 SO-ARM101 上实测”或“在 B601-DM 上实测”，其余结果为主机、mock 或仿真结果。

下文标记：**[待验证]** 表示代码已在版本中，但硬件检查尚未完成。

## 资产

| 文件 | 说明 |
|---|---|
| `rebot-teleop_1.6.6_riscv64.deb` | reCamera 软件包（`armd`、`rebot-vision`、视觉模型、RobStride 与 FashionStar 套件）。用 `opkg install` 或在 reCamera 控制台安装。 |
| `armd-1.6.6-riscv64-musl` | 单独的 `armd` 二进制。 |
| `rebot-vision-1.6.6-riscv64` | 单独的视觉二进制。 |
| `SHA256SUMS` | 以上文件的校验和。 |

SDK：`rebot-companion` `main` 的 `f62cbc8`，随 deb 安装在 `/usr/share/rebot-teleop/python`（见“SDK 与工具”）。

SHA256SUMS：

```
51d3eea2d217ac4648a51d607de28ce8a59c17d6470e94892f1f76b1fb79cc1a  armd-1.6.6-riscv64-musl
3cbe4e9ca6c2b69641aafcfe216b4c9e32a9e6f120e407cf8b69294e5fc6d7ac  rebot-teleop_1.6.6_riscv64.deb
ef025654063292c0f6ef3f00ec700966fdfbc3ec6f190fccf5122f2cd5bed343  rebot-vision-1.6.6-riscv64
```

## 新增内容

### 驾驶舱 WASM 笛卡尔点动（仍需 `?cart=wasm` 开启）

默认驾驶舱点动不变。数字为 30 % 驾驶舱速度下一次脚本手势的 TCP 或相机位移，由办公室 Pi 通过局域网运行浏览器脚本 `ux_compare_real.js` 得到；“WASM / 旧版”指同一手势分别用 `?cart=wasm` 与现有点动。

- **滞后上限不再随速度档缩放。** 1.6.4 中滞后上限速度乘了驾驶舱速度比例，而 twist 已缩放，30 % 时上限被应用了两次。现在上限只由伺服滞后决定，速度只缩放 twist 与关节速率（`6020c1b9`、`7a6d9ad8`、`3a92280e`）。B601-DM 实测，Simple 模式 30 %，改动前：前进 5.6 mm（旧版 17）、横移 3.1 mm（25.8）、升降 4.2 mm（18.5）。改动后（`1.6.5~dev4`，WASM / 旧版）：前进 22.5 / 25.8、横移 33.1 / 40、升降 21.6 / 30.2 mm。
- **Expert 视角摇杆沿用旧版关节映射。** 向右看只动 J5，向上看只动 J4，基座系与视图系相同；基座系视角速率上限 1.5 rad/s（WASM ABI `kin_abi` 3）。B601-DM 实测，Expert，30 %，相机旋转 WASM / 旧版：向上看 3.9 / 8.1 度，向右看 5.2 / 5.8 度（`dev4`）；改动前（`dev2`）向上看 2.8 / 7.1，向右看 0.5 / 5.6，且 J1、J6 也在动。
- **停滞自动重启。** 手势开始时页面停滞（无观测、无回显或点动 `MOTION_TIMEOUT`）而控件仍按住时，WASM 点动每次按压最多重启 3 次；停止、故障或限位停止之后不重启。仅在 mock 上测试。**[待验证]**
- **Expert 摇杆布局。** 指针按住期间 `#ext-banner` 不再显示或隐藏（此前会让 Expert 摇杆从手指下移开：桌面 74.8 px 降到 0，手机视口 91.9 px 降到 0；Playwright，mock）。**[待验证]**（真机手机上）。
- **SO-ARM101 最小速率高于伺服死区。** profile 的 `jog_lag.dead_band` 大于 0 时，点动每个关节至少以 dead_band / 0.25 s 指令，仍在所有上限之内。B601-DM（死区 0）不受影响。SO-ARM101 实测，Simple，半推前进，WASM / 旧版：改动前 6.6 / 29 mm，改动后 30 % 为 16.3 / 29.3 mm（`dev4`），60 % 为 16.9 / 35.4 mm。
- **Simple 模式左右为转向。** Simple 模式下左右摇杆驱动 J1，使相机跟随；前后仍为相机系，视角摇杆仍驱动手腕。原来的横移行为可用 `?simple_lr=strafe` 恢复。30 % 下右摇杆用例实测（`dev5`）：B601-DM J1 -14.4 度，J2 到 J6 不超过 0.2 度；SO-ARM101 J1 11.6 度，其余关节为 0。mock 按住 2 s：前进变化不超过 1.4 %，Expert 不超过 0.5 %。
- **地面余量。** 点动在地面加余量处停止（profile 的 `jog.floor_margin_m`，默认 5 mm），检查点为末端、`check_points_end_m` 和非基座连杆胶囊体；只有向下分量被限制时，横向和向上运动仍继续。mock：两种臂都在地面加余量处 0.01 mm 内停止。B601-DM 只读检查：标定桌面 9.8 mm，有效地面 6.8 mm，profile 地面 0。未在真机上运行地面拒绝（有接触风险）。**[待验证]**
- **关节限位停止模式。** 到达关节限位时，WASM 点动停止该关节并显示指明关节名称的提示（中英文）；profile 的 `jog.limit_mode` 选择模式，目前只有 `stop`。mock，B601-DM 与 SO-ARM101，J1 到 J5：在限位 0.00001 rad 内停止，0 次拒绝。**[待验证]**

### 旧版 owner 控制代码删除（第 1、2a、2b 步）

- 旧版 owner 控制路径被删除：第 1 步、2a 切片（`LegacyZeroCheckBackend`，净 -621 行）、2b 切片（grasp、place、calib_hover、measure_multiview、sequences 的旧版 prepare/begin 后端，净 -699 行）。不预期有用户可见变化，线上行为与 1.6.4 一致。
- 迁移测试时发现并修复了两个执行器路径缺陷：`measure_multiview` 未发布阶段；执行器 schema 缺少 `camera_mount`、实时工作空间与夹爪策略（`29231003`、`0c907377`）。两者在 1.6.4 中存在，不计划回移到 1.6.4.x。
- 其余旧版删除切片不在本版本。

### 多视角测量：耗时、高度范围、轮廓

本节所有结果均为 MuJoCo 仿真结果，未在真机上重复。

- **单次测量耗时。** 新增请求参数 `settle_dwell_s`（0 到 3 s，默认 1.0；0 表示只用静止判据）。360 次仿真（箱子、瓶子、香蕉）：1.6.4 设置（基线 80 mm、速度 0.3、驻留 1 s）总耗时 p50 为 25.5 s；基线 50 mm、速度 0.5、驻留 1 s 为 15.1 s；基线 80 mm、速度 0.5、驻留 0 为 8.9 s。仿真没有 Damiao 位置-速度滞后，驻留 0 的数字偏乐观。默认值 `baseline_m` 0.08 m 与 `speed_scale` 0.3 不变。
- **高度范围由几何推出。** 扫描上界由相机高度推出（相机高度减 5 cm，限制在 0.05 到 0.60 m）；请求中的 `max_height_m` 只能收窄、不能放宽。1.6.4 使用固定 0.12 m。仿真，瓶子高度误差 p50 由 107 mm 降到 0.9 mm。
- **高物体用顶部带取轮廓。** 仿真，箱子宽度误差 14.2 mm 降到 0.7 mm，长度误差 44.9 mm 降到 1.2 mm；香蕉在 0.4 mm 以内。瓶子宽度在仅 x 方向环绕时仍为 56 到 62 mm（需要 axes `xy`）。计算时间 p50 减少 52 到 75 %。
- `measure_multiview` 源码拆分为子模块（行为不变）。

### 抓取：测量证据与路线遥测

- **`measurement_ref`。** `measure_multiview` 把结果存入服务端持有的证据库，并给出 `measurement_ref`。抓取请求可携带 `measurement_ref`（字符串，不超过 128 字节），armd 把测得的高度和轮廓绑定到抓取规划。规则：凡携带 ref 的抓取（REST、WebSocket、dry-run）都先过同一个新鲜目标门禁，包括质量门禁回落到单视角规划时；测量结果不会缩小碰撞体积或所持物体体积；不带 ref 的抓取与 1.6.4 规划一致。拒绝码：`MEASUREMENT_REF_STALE`、`MEASUREMENT_REF_EXPIRED`、`MEASUREMENT_REF_TARGET_MOVED`、`MEASUREMENT_REF_MODEL_SWITCH`。提交围栏检查记录的返回位姿（`22140740`）。SDK：`Arm.grasp(detection, measure=...)` 转发 `MultiViewResult` 或 `measurement_ref` 字符串，`Arm.measure_multiview(max_height_m=...)` 传递高度上界。线上字段尚未写入 `docs/agent_action_api.md`。
- 仿真，每个用例 30 个种子，`--follower sim`：带多视角 ref 的抓取成功 99/120（82.5 %），同一测试台首轮的单视角规划为 30/120（箱子 top-down 23/30、adaptive 23/30；香蕉 27/30、26/30；`grasp-sim-rate-mview-fix3`）。剩余失败多为 `OPENING`（箱子）和 `TARGET_DISPLACED`。首轮基线早于仿真力矩证明容差的修正，两组数字的仿真设置不完全相同。
- **路线遥测。** 自适应抓取选路时写一条 INFO 日志，并把限幅摘要（`grasp_selection`：所选路线 `top_down` 或 `chord`、排序候选、拒绝原因、耗时与预算 ms）附在 dry-run 回复、已准入动作的 `measurement.grasp_selection` 和同步规划拒绝中（`docs/agent_action_api.md`）。摘要不跨异步边沿保留（租约丢失、中止），INFO 日志保留记录。未在真机抓取中读回。**[待验证]**
- SDK `Arm.grasp_search`（在已存视角间搜索，每一步走现有带围栏的动作）自 `d5a4353` 起在 `rebot-companion` `main`；没有 MCP 工具。

### 力矩 reducer 影子运行（PR2 与 PR3；不改变实际力矩决策）

- 力矩状态 reducer 与实际路径并行运行，按事件类型比较两者结论并记录分歧，不驱动力矩。`torque_shadow_enabled` 与 1.6.0 一样默认开启。
- PR2 新增按事件类型的计数器、`GET /api/v1/diagnostics/shadow-blackbox` 接口、Stop / Fault / Watchdog / LeaseLoss / FaultClear / 抓取状态更新的取样点，以及 `scripts/torque_shadow_report.py`（按类型覆盖报告，校验启动标识，拒绝负增量）。PR3 新增 reducer 模型扩展、由本臂速度和加速度限制推出的停止稳定上限（`max(vmax/amax) + 50 ms`，下限 100 ms），以及不经实际路径推导的静止门禁结论。
- 实际路径检查：影子关闭时，影子工作计数（`history_writes`、`tap_copies`、分配）保持 0。四种驱动（Damiao、Feetech、FashionStar、RobStride）在影子开关两种状态下写出的帧在一致性测试中相同（PR3，124 个用例）。debug 构建、mock 上取样点 p99 为 20.25 us。
- 在 SO-ARM101 上实测（详见“已测试”）：影子分歧数由 4（`dev7`）降到 1（`dev10`）再到 0（`dev11`、`dev12`）。
- 本版本中 reducer 在任何臂型上都不是权威路径。

### RobStride 与 FashionStar 适配器（依据文档，未做硬件测试）

- 新增 RobStride 驱动（型号 RS00 到 RS06、可配置 ID 与主机 ID、按轴限制、故障解码、电压读回）和基于半双工串口传输的 FashionStar 适配器；提供 profile `profiles/rebot_b601_rs.json`、`profiles/star_arm102.json`，单执行器台架 profile，套件 `kits/robstride`、`kits/fashionstar`（Star ARM102 为占位 URDF；所有硬件测量值标注“运动前先测量”），`rebot-teleop` 软件包会安装这些套件。代码只依据厂商文档编写。
- **两种适配器都标记为 `doc_based_unqualified`。** 驾驶舱显示提示；armd 运行仅台架准入模式：使能/失能（须先完成一次完整且无误的 `motor_scan`）、停止与急停、`motor_scan`，以及 `speed_scale` 不超过 0.1、步长不超过 0.1 rad、一次一个轴的单关节关节空间点动。笛卡尔点动、停靠/回零、重力补偿、策略、序列、抓取、放置、`measure_multiview` 和遥操作流以 `ADAPTER_UNQUALIFIED` 拒绝。驾驶舱速度选择器对这类适配器显示 5 % 与 10 %（默认 5 %）。Damiao 与 Feetech 机械臂不受影响（与合并前构建做过一致性测试）。
- **电机扫描。** `GET /api/v1/commissioning/motor_scan`（需 operator 角色）为只读的身份与电压扫描：机械臂已上力矩或在运动时返回 409；遇到 RX/TX 错误、型号不符、迟到或重复回复时按失败关闭处理，并返回原因码（`SCAN_REQUIRED`、`SCAN_AXIS_NO_REPLY`、`SCAN_BUDGET_EXHAUSTED`、`SCAN_RX_ERROR`、`SCAN_TX_ERROR`、`SCAN_STALE_OR_DUPLICATE`、`SCAN_MODEL_MISMATCH`），中英文文案均已提供。驾驶舱“电机设置”面板显示扫描表。RobStride 使用 Type 0 与 VBUS；FashionStar 使用 Ping 与只读型号检查。
- **首次上电指南：** `docs/rs_fs_first_power_on.md`（及 `.zh-CN.md`）：阶段 0 到 6（断电检查、`motor_scan`、台架抓包、链路丢失与看门狗、装配后整臂、停止/停靠/释放，以及解除 `doc_based_unqualified` 所需的证据）。`docs/rs_fs_bringup.md` 列出运动前需测量的 profile 字段。
- 仅在主机上测试：有状态的 CAN mock、PTY 串口测试和门禁运行（分支结束时 3935 个测试）。需要硬件的项目见指南和“尚未在硬件上验证”。`docs/rs_fs_bringup.md` 仍把 FashionStar 适配器列为 `AdapterStatus::Pending`；代码中 Linux 构建以上述仅台架模式准入它。

### 伺服辨识（记录器列与主机工具）

- armd 新增三个可空记录器列 `release_seq`、`fb_rx_t`、`fb_seq`；不改 tick 或驱动。Feetech 修复：新的位置轮询样本不再与缓存的回复 RX 时间配对（`e221e390`）。
- 主机工具 `rebot-servo-id` 在 `rebot-companion` `main` 的 `f62cbc8` 中。它只给出建议值，不修改设备 profile。SO-ARM101 上首次真机运行（`dev5`，J1 到 J5 在静止位，0.02 rad 阶跃，从 Pi 运行）：完整结束、无中止，运行后已停靠。时间常数 J1 0.029 s、J2 0.080、J3 0.237、J4 0.075、J5 0.111；死区 0.005 到 0.018 rad；只有 J5 被辨识，J1 到 J4 被拒绝（`UNIDENTIFIABLE_DELAY` 或 `NON_REPEATABLE`），原因是 Feetech 调度路径不写 `fb_rx_t` 且反馈为 25 Hz。证据 `hw-evidence/servoid-so-20261204/`。未在 B601-DM 上运行。

### SDK 与工具（`rebot-companion`，`main` 的 `f62cbc8`）

- **仿真到真机桥接**（`rebot_companion/s2r`，命令 `rebot-s2r convert`，指南 `docs/sim_to_real.md`）：在仿真 `.npz` 回合与 LeRobot v3.0 数据集之间互转（3 个回合、384 帧往返：state 与 action 误差 0.0）；`train_and_export.py --resume ... --data sim:0.7,real:0.3 --stats-from ...` 用加权的仿真与真机数据、冻结统计量微调 ACT-lite。干预录制、真机评测台和相机一致性检查尚不可用（指南第 1 节）。
- **`Arm.motor_scan()`** 与 MCP 工具 `motor_scan`（只读；`--read-only` 模式下也可用）调用 `GET /api/v1/commissioning/motor_scan`。
- `rebot-servo-id`（见伺服辨识）与 `measurement_ref` / `max_height_m` 透传（见抓取）。
- `Arm.grasp_search`（见抓取）。`.gitignore` 现在排除生成的场景产物（`MUJOCO_LOG.TXT`、`*.log`、`bundle*/`、`checkpoints*/`）。

## 已测试

### SO-ARM101，真机

- **最终代码：** 构建 `1.6.5~dev12.70dfd818`（`rebot-teleop` deb `ca8e3fc7…`），即不含版本号提交的发布代码。受控安装后运行 6 个场景循环（回零、关节运动、夹爪、运动中停止、停靠）：全部完成，机械臂 Idle，0 个故障。力矩影子：0 个分歧，0 个无法解释，0 条记录丢失。证据 `hw-evidence/shadow-so-dev12-20261205/`。
- **早期构建的力矩影子记录**（同样的 5 到 6 个场景循环）：`dev7` 一致 3 / 分歧 4；`dev10` 一致 9 / 分歧 1（停止稳定上限短于制动时间，已在 `50bb631f` 修复）；`dev11` 一致 10 / 分歧 0。停止事件按租约代次去重，因此每次运行观察到 1 或 2 个停止事件。
- **点动 A/B、旧版删除与关节限位**（`dev4`、`dev5`、`dev6`；30 %，Simple，WASM / 旧版）：`dev6` 前进 46.4 / 35.5 mm，半推 18.6 / 28.8，升降 32.4 / 29.1；0 次中止，停靠正常，与 `dev4`、`dev5` 一致。`dev4` 另有 60 % 数据。旧版删除后的冒烟：`dev4`（第 1 步）解锁、关节运动、两类点动和停靠通过；`dev6`（含 2a、2b 切片）A/B 0 次中止，停靠正常。
- **伺服辨识首次运行：** 见上（`dev5`）。

### B601-DM，真机

- **未在最终构建上测试。** B601-DM 自 2026-12-04 起不可用。最后的运行：`1.6.5~dev4`（旧版删除第 1 步冒烟：解锁、关节运动、两类点动、停靠，碰撞保护开启、低灵敏度，0 次中止）和 `dev5`（含 Simple 转向与地面余量的构建，0 次中止）。以下内容未在任何 B601-DM 构建上运行：旧版删除的 2a、2b 切片、力矩影子、带 `measurement_ref` 的抓取、抓取中的路线遥测、停滞自动重启、关节限位停止模式。

### 主机与仿真

- 发布 commit `83bd397d` 上的门禁：`cargo nextest` 运行 4010、通过 4010、跳过 17；clippy、riscv64 与 wasm32 构建、源码行数限制、WS 回放和驾驶舱 node 测试通过。此前集成分支在 `70dfd818` 之前的门禁：除一个计时测试（`tx_coalesce`，15.007 ms，超过其上限）外全部通过，该测试单独运行 3/3 通过。合并前各分支门禁：力矩 PR3 `cargo nextest` 3899（一个 `PLAN_STALE` 测试单独运行 3/3 通过）、RobStride/FashionStar 3935、1.6.5 合并 3909。
- `rebot-companion` `f62cbc8`（合入 `feat/grasp-mview-evidence` 与 `feat/servo-id` 之后）：受影响文件的测试 985 通过、39 跳过。`75b35c9`：定向运行（导入 `rebot.arm` 或 `rebot.client` 的文件、`mcp_server`、`s2r`）962 通过、38 跳过、1 个计时测试（`test_lease_lost_right_after_grant_is_not_lost`）单独运行 3/3 通过。完整套件未跑完：`test_real2sim` 渲染以 SIGABRT 中止，上一版 `main` 同样如此；完整运行超过 50 分钟仍未结束。
- 未测量：1.6.6 构建相对 1.6.4 的 SG2002 tick 时间、开启视觉时 SG2002 上的点动入口开销。

## 尚未在硬件上验证

- 最终构建上的 B601-DM（“已测试”中的全部项目）。
- RobStride 与 FashionStar 的任何硬件测试（清单见首次上电指南）。
- 真机上的 `measurement_ref` 抓取、`measure_multiview` 耗时与轮廓改动、路线遥测（真机抓取需要操作员在场）。
- 真机上的 `Arm.grasp_search`。
- 停滞自动重启、真机手机上的 ext-banner 修复、关节限位停止模式、地面余量拒绝。
- B601-DM 上的力矩影子；SO-ARM101 长时间空闲或断电重启后的力矩影子。
- B601-DM 上首次 `rebot-servo-id` 运行。
- 沿用自 1.6.4：不接机械臂电源启动时的 SAFE-HOLD，Wi-Fi 或广域网下的 WASM 点动。

## 已知问题

- SO-ARM101 `ENABLE_FAILED`（不可恢复，停在静止位且带力矩）：2026-12-04 在旧版 A/B 运行（`dev5`）中页面加载超时后出现；2026-12-05 在 `dev8` 第一个场景循环出现（`FEETECH_GOAL_MISMATCH`，“Servo 1 Enable proof expired”，所有关节无新鲜反馈）。两次都在操作员批准后通过驾驶舱清除。`dev10`、`dev11`、`dev12` 未再出现（使能一次成功）。原因未确定；对力矩影子代码的 codex 审查未发现对 Feetech 使能决策的改动（时序为当前假设）。
- SO-ARM101 半推比现有点动慢：30 % 为 16.3 / 29.3 mm，60 % 为 16.9 / 35.4 mm（WASM / 旧版，`dev4`）。全推更快（30 % 前进 46.6 / 36.7 mm）。
- B601-DM Expert 向上看在不同构建间有差异（相机旋转 `dev4` 3.9 度、`dev3` 5.8 度，旧版 8.1 与 7.8 度），原因未确定。B601-DM 在 30 % 下前进、横移、升降仍低于现有点动，因为滞后上限接近旧版 lead。
- 力矩影子的停止覆盖偏少：SO-ARM101 每次运行 1 次停止与 1 次停止-租约丢失事件。场景运行中 33 种事件类型有 19 种未被观察到（`dev11`）。
- RobStride 与 FashionStar：见指南。依据文档编写；出厂默认值和时序容差是需要实测的 profile 值（例如 RobStride 出厂电机 ID 127、FashionStar 绝对角度、`interval_ms`）。驾驶舱扫描表已在桌面宽度和 400 px 下检查。
- 仿真抓取结果取决于 MuJoCo 力矩证明容差，以及距基座 0.31 到 0.33 m 以内的摆放位置；1.6.4 中真机 B601-DM 的 top-down 香蕉抓取为 2/2。
- `rebot-servo-id`：两个审查发现尚未处理：过期的 RX 样本可通过完整性检查；一个时间戳在帧提交之后而非之前取得。
- 测试计时：`tx_coalesce` 与 `merge_b3_epoch_mirror…`（`PLAN_STALE`）在主机高负载下间歇失败，单独运行通过。
- 沿用自 1.6.4 且未重测：SO-ARM101 小步跟踪与禁区退出、B601-DM 大幅 J5 预动作时的 `BUS_LOSS`、碰撞保护默认关闭且阈值未标定、`TARGET_LOST` 1.0 s 帧窗口、不接机械臂电源启动时的 SAFE-HOLD、经 reCamera USB 链路驱动抓取。

## 不在本版本

- 力矩 reducer 作为权威路径（emitter、Feetech、Damiao、RobStride/FashionStar 各阶段）及旧比较器的删除。
- RobStride 与 FashionStar 的硬件认证（`doc_based_unqualified` 保持）。
- 把伺服辨识结果应用到设备 profile。
- armd 侧的多视角抓取搜索宏。
- 仿真到真机的第 3 到 5 步（干预录制、真机评测台、相机一致性检查）。
- WASM 点动设为默认；点动在关节限位处的位置优先策略。
- 旧版删除的其余切片、park-pending 重设计、碰撞保护第 1 阶段设备验收、D-RECOVER、D-SWEEP、T1b、D-EVID、错误信息改写（来自此前清单）。

## 升级说明

- 线上接口变化均为新增：记录器回合可能带 `release_seq`、`fb_rx_t`、`fb_seq`；抓取请求字段 `measurement_ref` 及上述拒绝码；dry-run 回复和拒绝详情中的 `grasp_selection`；测量参数 `settle_dwell_s` 与 `max_height_m`；`GET /api/v1/commissioning/motor_scan`；`GET /api/v1/diagnostics/shadow-blackbox`；拒绝码 `ADAPTER_UNQUALIFIED` 与 `SCAN_*`（仅 RobStride 与 FashionStar）；profile 键 `jog.floor_margin_m` 与 `jog.limit_mode`；WASM ABI `kin_abi` 3。忽略未知字段的客户端不受影响。
- 行为变化：使用 `?cart=wasm` 时，Simple 模式左右为转向（旧行为：`?simple_lr=strafe`）；速度按钮不再缩放滞后上限；点动在地面加 5 mm 处和关节限位处停止。默认点动以及所有 Damiao 与 Feetech 运动路径不变。
- `rebot-teleop` deb 会安装 RobStride 与 FashionStar 套件；`K92rebot-teleop` 选择 profile。`/usr/share/rebot-teleop/profile` 下的 profile 文件属于软件包，升级时被替换，与此前版本相同。软件包不向 `/userdata` 安装任何内容，因此其中的文件（`/userdata/local/apps/rebot-teleop.config.json` 中的设置、`/userdata/rebot-teleop/`）不会被替换。
- SDK：`rebot-companion` `main` 的 `f62cbc8` 新增 `rebot-s2r`、`rebot-servo-id`、`Arm.motor_scan`、MCP `motor_scan` 工具、`Arm.grasp_search` 以及 `measurement_ref` / `max_height_m` 透传。本地修改过 `examples/scenes/module_assembly/train_and_export.py` 的检出在拉取时会与 `s2r` 的改动冲突。
