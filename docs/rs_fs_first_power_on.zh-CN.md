# RobStride 与 FashionStar 首次上电调试清单

[English](rs_fs_first_power_on.md) | 中文

状态：RobStride（`rebot-rs` / reBot B601-RS）与 FashionStar（`fashionstar`、`star-arm102` / Star ARM102）当前均为 **`doc_based_unqualified`**，尚未经过实机硬件认证。

本清单汇总了 RobStride 驱动、FashionStar 半双工串口传输、FashionStar 适配器及套件配置文件中全部待实机验证项，并按严格顺序编排。请按阶段 0 至阶段 5 依次执行，不得跳步。在完成并归档[阶段 6](#阶段-6解除-doc_based_unqualified-所需的实机证据)的全部证据前，不得宣称通过硬件认证或移除 `doc_based_unqualified` 标记。

软件架构与套件文件清单见 [`rs_fs_bringup.zh-CN.md`](rs_fs_bringup.zh-CN.md)、[`kits/robstride/README.md`](../kits/robstride/README.md) 及 [`kits/fashionstar/README.md`](../kits/fashionstar/README.md)。

---

## 阶段 0 — 断电检查与离线配置校验

在**完全断电**状态下完成以下电气检查。两份默认配置均将 `hardware.physical_estop` 设为 `false` 且将 `resting_pose` 留空（`null`）；后续所有通电阶段中，操作员手边必须保留触手可及的物理断电开关。

| # | 适用范围 | 命令 / 驾驶舱操作 | 预期结果 | 需记录项 | 对应回填的配置字段 |
|---|---|---|---|---|---|
| 0.1 | 两款均需 | 断电测电源正负（`V+`/`GND`）阻抗，对照电机铭牌与线束手册核对电压/电流规格与线序（勿假设线色与 B601-DM 相同；FashionStar 涵盖 7.4 V / 12 V / 24 V 等多种电压等级）。 | `V+`/`GND` 无短路；极性正确，主控接口与电机电源共地，串联保险/断路器及物理断电开关触手可及。 | 电机铭牌型号、额定电压与峰值电流、电源型号与限流值、线束线序照片。 | `hardware.physical_estop`、`hardware.notes[]`、`_measure_before_motion.power_and_termination` |
| 0.2 | RobStride | 断电用万用表测 `CAN_H` 与 `CAN_L` 间电阻；核查控制板（如 reCamera B4 板载 124 Ω）与末端电机的终端电阻配置。 | `CAN_H`/`CAN_L` 实测约 60 Ω（总线物理两端各 120 Ω 终端电阻）。 | 实测阻值（Ω）、终端电阻位置、CAN 线缆长度。 | `_measure_before_motion.power_and_termination` |
| 0.3 | FashionStar | 核实舵机集线板与 USB 转串口适配器电气标准（单线半双工 TTL UART 或差分 RS-485 `A`/`B`）、终端电阻/上拉偏置，以及 Linux 串口权限（`ls -l /dev/ttyUSB*`、`groups`，确认 `ModemManager` 未占用端口）。 | 电气标准与舵机一致；串口设备可见、权限正常且无其他进程占用。 | 适配器芯片型号（CH340/FT232/CP2102/SC16IS752）、总线类型（TTL 或 RS-485）、设备节点路径、终端电阻或上拉阻值。 | `fashionstar.port`、`fashionstar.half_duplex.local_echo`、`_measure_before_motion.serial_port_and_baud`、`_measure_before_motion.power_and_termination` |
| 0.4 | 两款均需 | 先在 mock 模式下离线校验配置 JSON 与 URDF：<br>`armd --follower mock --config profiles/rebot_b601_rs.json --port 19101`<br>`armd --follower mock --config profiles/star_arm102.json --port 19102`<br>随后执行 `curl -s http://127.0.0.1:19101/api/v1/safety/describe`。 | `armd` 正常启动，配置与 URDF 校验无报错，`/api/v1/safety/describe` 展示 `physical_estop: false` 与 `doc_based_unqualified` 提示。 | 启动日志（确认无配置校验错误）。 | 上电前验证 `profiles/rebot_b601_rs.json` / `profiles/star_arm102.json` 合法性 |

---

## 阶段 1 — 只读 ID 扫描（`motor_scan`，不上力矩）

先在**台架单电机**上执行，再在 6 颗电机串联后重复执行。全程保持**力矩关闭**；若力矩开启或正在运动，`motor_scan` 会拒绝执行并返回 `409 MOTOR_SCAN_ARMED` 或 `409 MOTION_BUSY`。

| # | 适用范围 | 命令 / 驾驶舱操作 | 预期结果 | 需记录项 | 对应回填的配置字段 |
|---|---|---|---|---|---|
| 1.1 | RobStride | 启动 SocketCAN 并开启抓包：<br>`sudo ip link set can0 down 2>/dev/null \|\| true`<br>`sudo ip link set can0 up type can bitrate 1000000`<br>`ip -details -statistics link show can0`<br>`candump -ta can0 > /tmp/rs_scan.log` | `can0` 状态为 `ERROR-ACTIVE`，无 `BUS-OFF`、`ERROR-PASSIVE` 及收发错误计数。 | 实测波特率、`ip -details` 错误计数、电源空载电流。 | `_measure_before_motion.power_and_termination` |
| 1.2 | RobStride | 启动 `armd --follower rebot-rs --follower-port can0 --config profiles/rebot_b601_rs.json --port 19101`。<br>在**驾驶舱 → 设置 → 电机设置 → 扫描电机身份**点击扫描，或执行：<br>`curl -s http://127.0.0.1:19101/api/v1/commissioning/motor_scan` | 返回 HTTP `200`，`vendor: "robstride"`、`scan_kind: "robstride_type0"`、`read_only: true`、`torque_enabled: false`、`doc_based_unqualified: true`。各电机返回唯一 `uid` 及 `voltage_v`（若支持）。`candump` 仅见 `TYPE_GET_DEVICE_ID (0)` 与 `TYPE_PARAM_READ (17, 0x701C)`，无任何 `TYPE_ENABLE (3)` 或 `TYPE_MOTION_CONTROL (1)` 帧。 | 每轴 `motor_id`、`host_id`（`0xFD` 或实际值）、`uid`、电机型号（`rs-00`..`rs-06` 或 `custom`）、实测 `voltage_v` 与万用表比对、Type-17 应答延迟。 | `robstride.host_id`、`robstride.joints[].motor_id`、`robstride.joints[].model`、`robstride.joints[].supports_voltage`、`robstride.joints[].voltage_param_index` |
| 1.3 | FashionStar | 启动 `armd --follower star-arm102 --follower-port /dev/ttyUSB0 --config profiles/star_arm102.json --port 19102`（同步串口旁路抓包）。<br>在**驾驶舱 → 设置 → 电机设置 → 扫描电机身份**点击扫描，或执行：<br>`curl -s http://127.0.0.1:19102/api/v1/commissioning/motor_scan` | 返回 HTTP `200`，`vendor: "fashionstar"`、`scan_kind: "fashionstar_ping"`、`read_only: true`、`torque_enabled: false`、`doc_based_unqualified: true`。各已连舵机应答 `CMD_PING (0x01)`（`responded: true`），总线无任何力矩/角度/复位指令。若 `telemetry.reason_code == "TELEMETRY_UNAVAILABLE"`，驾驶舱展示中文提示。 | 实际舵机波特率（`115200` 或实测值）、每轴唯一 `servo_id`（`0..=253`，不得为 `0xFE`）、是否存在本地 TX 回显（`[0x12, 0x4C]`）、Ping 往返延迟、校验和/噪声计数。 | `fashionstar.port`、`fashionstar.baud_rate`、`fashionstar.joints[].servo_id`、`fashionstar.half_duplex.local_echo` |
| 1.4 | FashionStar | 按厂商手册在台架上发送目标固件的只读型号/版本查询指令，并抓取原始请求与响应字节。 | 返回确定性的只读应答，指令号与 `CMD_SET_SERVO_ANGLE`/`CMD_SET_TORQUE`/`CMD_RESET` 互不冲突。 | `cmd_id`、`request_payload` 十六进制、各型号的 `expected_response_content` 十六进制。 | `fashionstar.model_check`（`cmd_id`、`request_payload`、`expected_response_content`） |

---

## 阶段 2 — 台架单执行器固定使能 / 失能与总线抓包

将**单颗执行器**牢靠夹紧在台架治具上，**输出轴/舵盘空载**，使用限流台式电源供电，全程记录带时间戳的原始总线报文。

| # | 适用范围 | 命令 / 驾驶舱操作 | 预期结果 | 需记录项 | 对应回填的配置字段 |
|---|---|---|---|---|---|
| 2.1 | RobStride | 保持 `candump -ta can0` 录包，对台架单电机依次发送 `TYPE_ENABLE (3)` 与 `TYPE_STOP (4)`，并在无故障与故障状态下分别测试 `TYPE_STOP (data[0] = 1)` 清故障。 | Type 3 后电机正常锁轴，Type 4 后平稳释放无异常跳动；`TYPE_STOP (data[0]=1)` 清除故障并确保关扭。 | 原始 CAN 抓包：核实 Type-2 第 23..22 位（`mode_status`：`Reset`/`Calibration`/`Motor`）是否在 Type 3/4 后确定性反映真实力矩通断，以及 Type-21（`0x15`）故障是否随之清除。 | 解除 `doc_based_unqualified`（`TorqueOutcome`/`TorqueReg`）的必需证据；未验证前不修改状态 |
| 2.2 | RobStride | 发送低增益、小幅度 `TYPE_MOTION_CONTROL (1)` 指令（小 `kp`、小 `kd`、`t_ff = 0`、`Δq = ±0.1 rad`），对照实体量角器与温度计核验位置、速度、力矩与 `mos_temperature`（`0.1 °C`）缩放。 | 电机轴平滑转动对应角度；Type-2 解码出的位置、速度、力矩与温度与实测一致。 | 实测 `p_min/max`、`v_min/max`、`t_min/max`、`kp_min/max`、`kd_min/max`、保守 `default_kp`/`default_kd`，以及是否需要非 MIT 模式（未实测前保持 `control_mode: "impedance"`）。 | `robstride.default_kp`、`robstride.default_kd`、`robstride.joints[].limits`（`p_min`、`p_max`、`v_min`、`v_max`、`kp_min`、`kp_max`、`kd_min`、`kd_max`、`t_min`、`t_max`） |
| 2.3 | RobStride | 在台式电源上诱发可控轻微故障（如欠压），观察 Type-2（第 21..16 位 `fault_flags`）与 Type-21（`0x15` 详细故障/告警位）帧；同时测试 `PARAM_VBUS (0x701C)` 轮询间隔。 | 故障位解码与实测一致，无未识别的 `unknown_bit_<n>`；`0x701C` 回读不挤占 Type-2 反馈带宽。 | 实机固件的 Type-2 与 Type-21 位定义及上报频率、`0x701C` 误差与延迟。 | `robstride.joints[].supports_voltage`、`robstride.joints[].voltage_param_index` |
| 2.4 | FashionStar | 在真实 USB-UART / RS-485 适配器上，抓取 `CMD_PING (0x01)`、`CMD_QUERY_SERVO_ANGLE (0x0A)`、`CMD_QUERY_RAW_MAGNETIC (0x0C)`、`CMD_QUERY_STATUS (0x1E)`、`CMD_BATCH_QUERY_ANGLES (0x20)` 的带时间戳收发波形；注入截断请求前缀测舵机解析器复位静默时间。 | 半双工收发无冲突，截断前缀后等待静默窗口即可恢复正常通信而不损坏下一帧。 | 实测 `tx_fifo_allowance`（发送 FIFO + RS-485 DE/RE 切换）、`rx_fifo_drain_allowance`（USB 延迟定时器，留意 FTDI 默认 16 ms 与低延迟 1–2 ms 差异）、最坏 `reply_wire_window`、`device_parser_reset_quiet`、`rx_to_tx_turnaround`（注意：若 `> 0` 需复核 `rt_service_survey` 的 `WouldBlock` 退让）、`local_echo`。 | `fashionstar.half_duplex.{tx_fifo_allowance, rx_fifo_drain_allowance, reply_wire_window, device_parser_reset_quiet, rx_to_tx_turnaround, local_echo}` |
| 2.5 | FashionStar | 发送 `CMD_SET_TORQUE (0x1A)`（`1` 开、`0` 关），前后抓取 `CMD_QUERY_STATUS (0x1E)`；在台式电源上诱发可控欠压/堵转以观察 `status` 字节变化。 | `1` 时锁轴、`0` 时松轴；`0x1E` 返回准确 `voltage_v`（mV）、`temperature_c`（°C）、`current_ma`（mA）及 `status` 字节。 | 使能/失能及故障前后的原始 `0x1E` 字节；确认是否存在可因果证明力矩通断的标志位；记录故障/过压/欠压/过温/过流/堵转/掉电复位各 bit 掩码与欠压阈值。 | `fashionstar.status_poll.status_bits.{fault_mask, overvoltage_mask, undervoltage_mask, overtemp_mask, overcurrent_mask, stall_mask, power_reset_mask, brownout_voltage_v}` |
| 2.6 | FashionStar | 以保守 `interval_ms` 与 `power_limit` 发送小角度 `CMD_SET_SERVO_ANGLE (0x08)`（`±5°` = `±50` 十分之一度）；对比 `power = 0` 与非零值；检查 `0x08`/`0x1A` 是否有应答帧；测试 6 舵机串行轮询 `0x1E` 的总线带宽。 | 舵盘平稳转动 ±5°，`0x0A` 回读角度与实测吻合，6 舵机混合轮询不丢帧。 | `0x08`/`0x1A` 是否返回 ACK（`expect_reply_on_set_commands`）、`power = 0` 与 `power = 1000` 实机语义、每轴安全 `interval_ms`/`power_limit`、6 舵机可承受的 `poll_interval` 与 `telemetry_max_age`。 | `fashionstar.half_duplex.expect_reply_on_set_commands`、`fashionstar.joints[].{interval_ms, power_limit}`、`control_mode[].limits.{interval_ms, power_limit}`、`fashionstar.status_poll.{poll_interval, telemetry_max_age}` |

---

## 阶段 3 — 断链、看门狗、故障注入与掉电重启

仍在**台架单执行器（空载固定）**状态下执行。

| # | 适用范围 | 命令 / 驾驶舱操作 | 预期结果 | 需记录项 | 对应回填的配置字段 |
|---|---|---|---|---|---|
| 3.1 | RobStride | 使能状态下暂停主机 CAN 发送或拔掉 `can0`；通过 Type 17（`TYPE_PARAM_READ`）核查候选 CAN 超时/看门狗参数索引。 | 明确断链后电机是自由滑行、刹车还是持续保持；`armd` 检测到反馈超时/断链并锁存故障。 | 看门狗参数 `param_index`、原始单位/值（`expected_raw`）、超时时间、超时后力矩状态及掉电后是否需 `TYPE_SAVE_PARAMS (22)`。未验证前保持 `restore_enabled: false`。 | `robstride.watchdog.{param_index, expected_raw, restore_enabled}` |
| 3.2 | RobStride | 力矩关闭下记录原始位置，发送 `TYPE_SET_ZERO (6)`（分别测不带与带 `TYPE_SAVE_PARAMS (22)`），断电重启后再读位置；另测使能中掉电重启，确认 `Motor -> Reset` 检测生效。 | 明确 `TYPE_SET_ZERO` 掉电是否保持以及 `zero_sta`/`mechPos` 回读是否稳定；`motor_id` 掉电保持。 | 置零前、置零后、掉电重启后的原始角度（带/不带 type 22）；掉电时的 `reset_detected_mask` 记录。 | 解除 `HW_ZERO_UNVERIFIED`（`motor_zero_support()` 代码门禁）所需证据 |
| 3.3 | FashionStar | 使能状态下分别执行：（a）暂停主机串口发送/断开总线；（b）传输中途拔掉 USB 串口；（c）制造欠压或断电重启后重连。 | `armd` 对 `EIO`/`ENXIO`/短写 fail-closed（`DirtyPartialTx`）直至破坏性恢复完成；断链锁存故障；重连后不接受陈旧或残缺帧。 | 串口静默时舵机行为（保持/释力/超时）、插拔恢复时间、掉电复位位 `power_reset_mask`/`brownout_voltage_v` 触发情况，以及 `servo_id`/`baud_rate`/`zero_offset` 掉电持久性。 | `fashionstar.status_poll.status_bits.{power_reset_mask, brownout_voltage_v}`、`fashionstar.half_duplex.device_parser_reset_quiet` |

---

## 阶段 4 — 整臂联调：断力矩测量与慢速小幅运动（方向、零位、限位）

仅在**全部 6 颗执行器通过阶段 1–3**、整臂固定于稳固底座、工作区清空且物理断电开关触手可及时进入本阶段。

| # | 适用范围 | 命令 / 驾驶舱操作 | 预期结果 | 需记录项 | 对应回填的配置字段 |
|---|---|---|---|---|---|
| 4.1 | 两款均需 | **力矩关闭**且只读遥测运行（`GET /api/v1/commissioning/motor_scan` 或实时观测流），用手逐轴将 J1..J6 扫过完整机械行程。 | 6 轴读数连续有限，无丢帧或跳变。 | 每轴机械硬限位（rad）、内缩后的保守软限位 `min_position`/`max_position`、各电机正转方向与 URDF `<axis>` 的对应关系。 | `limits[].{min_position, max_position, max_velocity, max_acceleration}`、`planned_max_velocity`、`chain.joints[].sign` |
| 4.2 | 两款均需 | **力矩关闭**下将机械臂摆至文档定义的机械零位姿态，记录各轴电机原始读数；可配置 `zero_reference` 后在**驾驶舱 → 设置 → 电机设置 → 软件零位标定**执行 `method: "software"` 标定。 | 机械零位下校准后关节角接近 `0.0 rad`，软件零位写入 `calibration.json` 持久生效。 | 机械零位时的各轴原始角、FashionStar 磁编码器中点（`0..4095`）、目标 `home_positions`。 | `chain.joints[].offset_rad`、`home_positions`、`zero_reference`、`fashionstar.joints[].zero_offset` |
| 4.3 | 两款均需 | 实测末端包络、底座净空、桌面高度（`floor_z_m`）、各连杆长度、关节原点/轴向、连杆质量/质心及折叠停靠位（断力矩验证机械臂停靠稳定且支撑力矩低）。 | 所有几何与惯量均来自实机测量（无占位值）。B601-RS 需核对 `assets/ReBot_Arm_RS.urdf` 与 `rs_arm.xml` 的质量差异；Star ARM102 需替换 `star_arm102.placeholder.urdf` 中全部 `MEASURE BEFORE MOTION` 字段并计算 `sha256sum`。 | 实测 URDF 及 `sha256sum`、工作空间盒/桌面/臂展、`check_points_end_m`、`link_capsules`、`self_collision_pairs`、折叠 `resting_pose` 与容差。 | `urdf`、`urdf_sha256`、`kinematics`、`gravity_model`、`chain`、`workspace.*`、`link_capsules`、`self_collision_pairs`、`resting_pose` |
| 4.4 | 两款均需 | 用 mock 模式离线校验更新后的配置：<br>`armd --follower mock --config <measured-profile.json> --port 19101`<br>再连接真机启动 `armd`（操作员守在断电开关旁），查询 `GET /api/v1/owner/status` 与 `GET /api/v1/safety/describe`。 | mock 校验零报错；真机 `armd` 报告 `effective_owner: "executor"`、已加载目标 `profile_id`，并在未认证前显示 `doc_based_unqualified` 提示。 | `/api/v1/owner/status` 与 `/api/v1/safety/describe` 返回内容。 | 确认更新后的配置可在实时执行器正常加载 |
| 4.5 | 两款均需 | 操作员手放物理断电开关上，使能后在**驾驶舱关节微调**中以低速上限逐轴执行小幅单关节运动（FashionStar `<= 0.05 rad`，RobStride `<= 0.1 rad`）。 | 每轴按预期 URDF 方向平稳移动，位置跟随误差在容差内，总线电压与电机温度正常。 | 各轴指令角与实测角、跟随误差、方向复核（`+1.0`/`-1.0`）、带载电压跌落与温升。 | 终验 `limits[]`、`chain.joints[].sign`、`robstride.default_kp/kd`、`fashionstar.joints[].{interval_ms, power_limit}` |

---

## 阶段 5 — 停止（Stop）、急停（E-Stop）、收纳（Park）与释放（Release）

测试 `Park`、`Release` 或关闭 `armd` 时，在确认力矩已关闭或切断机械臂电源前，必须始终有人员**人工支撑机械臂**。

| # | 适用范围 | 命令 / 驾驶舱操作 | 预期结果 | 需记录项 | 对应回填的配置字段 |
|---|---|---|---|---|---|
| 5.1 | 两款均需 | 在单轴慢速移动过程中，点击**驾驶舱 → 停止**（`POST /api/v1/motion/stop`）。 | 机械臂平稳减速并保持当前位置，无过冲或误报故障。 | 制动距离/时间及保持位置稳定性。 | 验证 `limits[].max_acceleration` |
| 5.2 | 两款均需 | 在单轴慢速移动过程中，点击**驾驶舱 → 急停**（`POST /api/v1/safety/estop`），验证后续运动指令被拒绝，再点击**清除故障**（`POST /api/v1/safety/clear_fault`）。 | 机械臂立即停止并锁存 `EStop`；显式清除前拒绝一切运动；清除瞬间无跳动。 | 急停响应延迟、急停与清除期间的总线日志、清除后状态。 | 验证急停与清故障路径 |
| 5.3 | 两款均需 | 人工支撑机械臂，依次测试**收纳（Park）**（`resting_pose` 实测填入后）、**关闭力矩**，以及 **SAFE-HOLD 释放 / 停止 `armd`**。 | `resting_pose: null` 时自动关扭被拒绝（`ARM_NOT_AT_RESTING_POSE` / `TORQUE_OFF_WOULD_DROP`）；填入实测 `resting_pose` 后 Park 回到折叠停靠位并安全关扭。FashionStar 在完成阶段 6 证据前保持 `hold_cadence_blocks_release = true`（禁止 SAFE-HOLD 自动释放）。 | 停靠位实测偏差、停靠支撑力矩/电流，确认关扭及停服务时机械臂无坠落。 | `resting_pose`（各轴角度、容差及支撑力矩/负载上限） |

---

## 阶段 6 — 解除 `doc_based_unqualified` 所需的实机证据

在归档以下全部台架与整臂实测证据并通过评审前，**不得**移除 `doc_based_unqualified` 标记，也不得修改 `enable_state()`、`TorqueOutcome`、`hold_cadence_blocks_release()`、`watchdog.restore_enabled` 或 `motor_zero_support()` 的保守状态：

### 通用证据要求（RobStride 与 FashionStar 均需）

1. **因果力矩状态证据**：带时间戳的总线抓包（`candump` 或串口旁路录包），证明存在可归因到硬件的确定性反馈信号，能在使能、失能、故障与掉电重启后可靠区分“有扭矩”与“无扭矩”（变更 `TorqueReg::Unknown` / `TorqueOutcome::Unconfirmed` / `EnableState::Unknown` 的前置条件）。
2. **故障与断链证据**：实测故障触发、故障清除（确认无意外运动）、断链/静默响应及重连恢复记录。
3. **完整实测 Profile**：全部 `_measure_before_motion` 占位项已替换为实机数据（`limits[]`、`chain.joints[].sign`、`offset_rad`/`zero_offset`、`home_positions`、`workspace`、实测 URDF 与 `urdf_sha256`、`resting_pose`），且通过 `--follower mock` 校验与整臂阶段 4–5 验证。
4. **Stop / E-Stop / Park / Release 证据**：实机日志与观测曲线，确认 Stop 保持、E-Stop 停机清障及人工保护下 Park/Release 无坠落。

### RobStride 专项要求（`rebot-rs`）

- 实测确认 `TYPE_ENABLE (3)` 与 `TYPE_STOP (4)`（含 `data[0] = 1` 清故障）后 Type-2 第 23..22 位（`mode_status`）具备因果力矩状态语义。
- 实测核定出货电机固件对应的 `RobStrideLimits`（`p`/`v`/`t`/`kp`/`kd`）与 Type-2 / Type-21（`0x15`）故障位定义。
- 实测确认 `PARAM_VBUS (0x701C)` 读数精度及总线带宽开销。
- 开启 `robstride.watchdog.restore_enabled = true` 前：实测确认 `param_index`、原始量程（`expected_raw`）、超时动作以及 RAM/Flash 持久性（`TYPE_SAVE_PARAMS = 22`）。
- 解除 `RobStrideArmDriver::motor_zero_support()` 中的 `HW_ZERO_UNVERIFIED` 前：实测确认 `TYPE_SET_ZERO (6)`（含/不含 `TYPE_SAVE_PARAMS = 22`）掉电持久性及 `zero_sta`/`mechPos` 回读可靠性。
- 开放非 MIT 模式前：实测确认 `0x7005` 模式切换握手与反馈语义。

### FashionStar 专项要求（`fashionstar`、`star-arm102`）

- 在真实目标 USB-UART / RS-485 适配器上实测 `HalfDuplexProfile` 全部时序参数（`tx_fifo_allowance`、`rx_fifo_drain_allowance`、`reply_wire_window`、`device_parser_reset_quiet`、`rx_to_tx_turnaround`、`local_echo`、`expect_reply_on_set_commands`），并完成真机故障注入（USB 热拔插、帧中断写、总线冲突、掉电重启）。
- 实测确认 `CMD_SET_TORQUE (0x1A)` + `CMD_QUERY_STATUS (0x1E)` 的因果力矩证据及 `status` 字节完整位掩码（`fault_mask`、`overvoltage_mask`、`undervoltage_mask`、`overtemp_mask`、`overcurrent_mask`、`stall_mask`、`power_reset_mask`、`brownout_voltage_v`）——解除 `doc_based_unqualified` 与 `hold_cadence_blocks_release()` 的必要条件。
- 实测确认 `CMD_SET_SERVO_ANGLE (0x08)` 应答语义、`interval_ms`、`power_limit` 与 `power = 0` 含义。
- 实测确认 6 舵机总线上 `CMD_QUERY_STATUS (0x1E)` 与 `CMD_QUERY_SERVO_ANGLE (0x0A)` 并发轮询的 `poll_interval` 与 `telemetry_max_age` 预算。
- 实测采集目标固件只读 `FashionStarModelCheckConfig` 指令与期望应答字节（或明确决策保持仅 Ping 发现）。
- 产出完整实测 Star ARM102 URDF（替换 `star_arm102.placeholder.urdf`），并补齐 `urdf_sha256`、`kinematics`、`gravity_model`、`workspace` 与 `resting_pose`。
