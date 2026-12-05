# RobStride 与 FashionStar 硬件上电与调试指南

[English](rs_fs_bringup.md) | 中文

状态：两款适配器均为 **`doc_based_unqualified`**。RobStride（`rebot-rs`）与 FashionStar（`fashionstar` / `star-arm102`）均未经过实机认证。在下方台架与整臂检查全部完成并记录证据前，不得宣称已通过硬件认证。

## 当前软件状态

| 适配器 | CLI `--follower` | 执行器准入（`src/rt_core/executor/owner.rs`） | Profile 与 URDF | 套件手册 |
|---|---|---|---|---|
| **RobStride**（reBot B601-RS） | `rebot-rs` | `AdapterStatus::Ready`，带 `doc_based_unqualified = true`；必须显式传 `--config`；无法归因的力矩证据保持 `Unknown` → 进入 `SAFE-HOLD` | [`profiles/rebot_b601_rs.json`](../profiles/rebot_b601_rs.json) + `assets/ReBot_Arm_RS.urdf`（所有硬件测量项标明 `measure before motion`） | [`kits/robstride/README.md`](../kits/robstride/README.md) |
| **FashionStar**（Star ARM102） | `fashionstar`、`star-arm102` | Linux 构建为 `AdapterStatus::Ready`（非 Linux 构建为 `AdapterStatus::Pending`，于打开串口前拒绝启动），以台架模式 `doc_based_unqualified = true` 准入；必须显式传 `--config` | [`profiles/star_arm102.json`](../profiles/star_arm102.json) + [`kits/fashionstar/profile/star_arm102.placeholder.urdf`](../kits/fashionstar/profile/star_arm102.placeholder.urdf)（`kinematics`/`workspace`/`resting_pose` 实测前留空） | [`kits/fashionstar/README.md`](../kits/fashionstar/README.md) |

## 运动前实测门禁

两份 profile 均显式设置 `hardware.physical_estop = false` 且省略 `resting_pose`（禁止自动释放力矩）。在驱动整臂运动前，必须实机测量并记录以下各项：

1. **关节限位（`limits[]`）**：逐轴实测机械硬限位，留出安全软限位余量与保守初始速度/加速度上限。
2. **关节方向（`chain.joints[].sign`）**：核实 J1..J6 电机正方向与 URDF `<axis>` 一致。
3. **零位偏置（`chain.joints[].offset_rad`、`home_positions`）**：对照电机原始读数记录机械零位姿态。
4. **净空与碰撞包络（`workspace`、`check_points_end_m`、`link_capsules`、`self_collision_pairs`）**：实测末端包络、`floor_z_m`、底座与桌面净空。
5. **总线标识与传输参数**：台架单颗逐一核实电机 ID、主机 ID（RobStride 默认 `0xFD`）、总线波特率及协议量程（`RobStrideLimits` 型号量程或 FashionStar `interval_ms`/`power_limit`）。
6. **URDF 几何与惯量**：核实 B601-RS `assets/ReBot_Arm_RS.urdf` 连杆质量；在 Star ARM102 启用 `kinematics: "Urdf"` 或 `gravity_model: "Urdf"` 前，将 `star_arm102.placeholder.urdf` 中全部占位值替换为实测值并填写 `urdf_sha256`。

修改 profile 后先用 `--follower mock` 离线校验：

```bash
armd --follower mock --config profiles/rebot_b601_rs.json --port 19101
armd --follower mock --config profiles/star_arm102.json --port 19102
```

## 两阶段首次上电门禁

整合后的分步首次上电清单（断电检查 → `motor_scan` → 台架抓包 → 断链/看门狗/掉电重启 → 整臂慢速小幅运动 → Stop/Park/Release → 解除 `doc_based_unqualified` 所需证据）见 [`rs_fs_first_power_on.zh-CN.md`](rs_fs_first_power_on.zh-CN.md)。

详细接线、供电、终端电阻、ID 配置与分步清单见各厂商套件 README：

- **RobStride**：[`kits/robstride/README.md`](../kits/robstride/README.md#first-power-on-checklist)
- **FashionStar / Star ARM102**：[`kits/fashionstar/README.md`](../kits/fashionstar/README.md#first-power-on-checklist)

两款均遵循同一推进顺序：

1. **断电检查**：核实电源极性、无电源短路、共地、CAN 两端 120 Ω 终端电阻（约 60 Ω）或 RS485/TTL 半双工偏置，以及触手可及的物理断电开关。
2. **阶段 A — 台架单电机（夹紧固定、输出轴空载、全程总线抓包）**：
   - 使能前先做只读 ID 发现（RobStride `TYPE_GET_DEVICE_ID = 0`；FashionStar `CMD_PING = 0x01`、`CMD_QUERY_SERVO_ANGLE = 0x0A`、`CMD_QUERY_STATUS = 0x1E`）。
   - 抓取使能/失能报文（`TYPE_ENABLE`/`TYPE_STOP` 或 `CMD_SET_TORQUE`），核实返回是否构成因果力矩状态证据。
   - 用低增益/小幅度指令核实方向、缩放、ACK 语义及遥测解码。
   - 核实故障上报与清除、断链/看门狗超时行为，以及掉电重启持久性。
3. **阶段 B — 整臂联调**：
   - 断力矩手动扫全行程，测得限位、方向、零位、停靠位与净空；更新 profile 并通过 `--follower mock` 校验。
   - 操作员守在断电开关旁受监督使能；逐轴慢速小幅运动；核实 `Stop`、`E-Stop`、`Park` 与 `Release`（确认断力矩或切断电源前始终人工支撑机械臂）。

## 仍需实机验证项（`needs hardware`）

- **RobStride（`rebot-rs`）**：`TYPE_ENABLE`/`TYPE_STOP` 因果力矩状态证据；具体电机型号的 `RobStrideLimits` 量程与故障位定义；板载 CAN 看门狗寄存器与启动恢复；`TYPE_SET_ZERO (6)` 与 type 22 保存的掉电持久性；B601-RS 实际限位、方向、零位、工作空间净空、停靠位与连杆质量；电源电压/电流规格与终端电阻实测。
- **FashionStar（`fashionstar`、`star-arm102`）**：真实 USB-UART/RS485 硬件上的有界 Linux 串口传输与半双工回显/FIFO 恢复实机认证（Linux 构建以台架模式 `doc_based_unqualified` 准入，非 Linux 构建为 `AdapterStatus::Pending`）；`CMD_SET_TORQUE (0x1A)` / `CMD_QUERY_STATUS (0x1E)` 力矩状态与 `status` 字节语义；`CMD_SET_SERVO_ANGLE (0x08)` 应答及 `power = 0` 语义；6 舵机总线状态/温度/电压/电流轮询预算；断链/看门狗行为与启动恢复；Star ARM102 实测 URDF 几何与惯量、限位、方向、零位、净空与停靠位；物理总线电气标准（TTL 或 RS485）、波特率、电源规格与终端/上拉实测。
