# RobStride 与 FashionStar 首次上电调试清单

[English](rs_fs_first_power_on.md) | 中文

状态：RobStride（`rebot-rs` / reBot B601-RS）与 FashionStar（`fashionstar`、`star-arm102` / Star ARM102）当前均为 **`doc_based_unqualified`**，尚未经过实机硬件认证。

在 `doc_based_unqualified` 生效期间，`armd` 在准入层强制执行**台架模式（bench-only mode）**与**完整干净扫描门禁**：
- **允许**：上电/断电（上电前须完成一次完整且干净的 `motor_scan`）、停止/急停（stop/E-stop）、只读 `motor_scan`，以及单关节关节空间点动（`speed_scale <= 0.1`、单步幅值 `<= 0.1 rad`，且**每次仅允许单轴运动**，任意其他轴实测 `|velocity| > 配置静止速度容差`（默认 `0.01 rad/s`）或存在活动轨迹时均拒绝）。
- **拒绝（`ADAPTER_UNQUALIFIED`）**：笛卡尔点动、收纳/回零（park/home）、重力补偿、策略运行、动作序列、抓取/放置、`measure_multiview`、遥操 servo 流、重叠多轴点动，以及超速/大步距点动。
- **扫描门禁（`SCAN_*`）**：仅对 `doc_based_unqualified` 适配器生效——仅当最近一次 `motor_scan` **完整且干净**（全部配置轴均在窗口内应答、无总线接收/发送错误、无陈旧/重复应答、且若配置了 `model_check` 则全部通过）时才允许上电；启动后未扫描或任意不完整/异常扫描均拒绝上电并返回具体原因码（`SCAN_REQUIRED`、`SCAN_AXIS_NO_REPLY`、`SCAN_BUDGET_EXHAUSTED`、`SCAN_RX_ERROR`、`SCAN_TX_ERROR`、`SCAN_STALE_OR_DUPLICATE`、`SCAN_MODEL_MISMATCH`）。已认证适配器（Damiao、Feetech）不使用该扫描门禁。

本清单汇总了 RobStride 驱动、FashionStar 半双工串口传输、FashionStar 适配器及套件配置文件中全部待实机验证项，并按严格顺序编排。请按阶段 0 至阶段 5 依次执行，不得跳步。在完成并归档[阶段 6](#阶段-6解除-doc_based_unqualified-所需的实机证据)的全部证据前，不得宣称通过硬件认证或移除 `doc_based_unqualified` 标记。

软件架构与套件文件清单见 [`rs_fs_bringup.zh-CN.md`](rs_fs_bringup.zh-CN.md)、[`kits/robstride/README.md`](../kits/robstride/README.md) 及 [`kits/fashionstar/README.md`](../kits/fashionstar/README.md)。

---

## `curl` 命令操作员解锁（Bearer Token）

开启操作员鉴权后，受保护接口（如 `GET /api/v1/commissioning/motor_scan`）必须携带操作员 Bearer Token。务必通过标准输入或环境变量传入 PIN（**严禁**在命令行参数中明文书写 PIN 或留存在 shell 历史中）：

```bash
# 无回显交互读取 PIN（或从安全会话导出 ARMD_OPERATOR_PIN）
read -r -s -p "Operator PIN: " ARMD_OPERATOR_PIN && echo
TOKEN="$(printf '{"pin":"%s","set_cookie":false}' "$ARMD_OPERATOR_PIN" \
  | curl -sf -X POST http://127.0.0.1:19101/api/v1/auth/unlock \
      -H 'Content-Type: application/json' --data-binary @- \
  | jq -r '.token')"
unset ARMD_OPERATOR_PIN
```

后续每条受保护的 `curl` 请求均需携带 `-H "Authorization: Bearer $TOKEN"`（FashionStar 请将端口 `19101` 替换为 `19102`）。

### 通过驾驶舱或 WebSocket 执行单关节台架点动

在**驾驶舱**中，`doc_based_unqualified` 适配器会自动将速度档位切换为 **`5%` / `10%` 台架预设**（默认 **`5%`** → `speed_scale = 0.05`；`10%` → `speed_scale = 0.1`；已认证机械臂仍保持 30%/60%/100%）。若需脚本发送单关节 `/api/v1/motion/jog`（不存在 REST 点动接口，运动指令均经由持有租约的 WebSocket `/api/v1/ws` 发送），可使用 Node 22+ 或 SDK：

```js
// 用法：TOKEN=... PORT=19101 DELTA_RAD=0.05 node bench_jog.mjs
const port = process.env.PORT || '19101';
const delta = Number(process.env.DELTA_RAD || '0.05'); // |delta| <= 0.1 rad
const headers = process.env.TOKEN ? { Authorization: `Bearer ${process.env.TOKEN}` } : {};
const ws = new WebSocket(`ws://127.0.0.1:${port}/api/v1/ws`, { headers });
let epoch = null, gen = null, pos = null, hb = null;
ws.addEventListener('message', (ev) => {
  const m = JSON.parse(ev.data);
  if (m.type === 'observation' && epoch == null) {
    epoch = m.epoch_id; pos = m.positions.slice();
    ws.send(JSON.stringify({ type: 'acquire_lease', seq: 1, client_id: 'bench-cli', force: false }));
  } else if (m.type === 'lease_granted') {
    gen = m.generation;
    hb = setInterval(() => ws.send(JSON.stringify({
      type: 'heartbeat', client_id: 'bench-cli', generation: gen, epoch_id: epoch, timestamp_ms: Date.now(),
    })), 150);
    const target = pos.slice(); target[0] += delta;
    ws.send(JSON.stringify({
      type: 'command', request_id: 1, path: '/api/v1/motion/jog',
      body: { target_positions: target, speed_scale: 0.05 }, // 0.05 (5%) 或 0.1 (10%)
      generation: gen, epoch_id: epoch, client_id: 'bench-cli',
    }));
  } else if (m.type === 'command_ack' || m.type === 'command_reject') {
    console.log(m); clearInterval(hb); ws.close();
  }
});
```

---

## 阶段 0 — 断电检查与离线配置校验

在**完全断电**状态下完成以下电气检查。随仓配置均将 `hardware.physical_estop` 设为 `false` 且将 `resting_pose` 留空（`null`）；后续所有通电阶段中，操作员手边必须保留触手可及、且位于**运动包络之外**的物理断电开关。

| # | 适用范围 | 命令 / 驾驶舱操作 | 预期结果 | 需记录项 | 对应回填的配置字段 |
|---|---|---|---|---|---|
| 0.1 | 两款均需 | 断电测电源正负（`V+`/`GND`）阻抗，对照电机铭牌与线束手册核对电压/电流规格与线序（勿假设线色与 B601-DM 相同；FashionStar 涵盖 7.4 V / 12 V / 24 V 等多种电压等级）。 | `V+`/`GND` 无短路；极性正确，主控接口与电机电源共地，串联保险/断路器及物理断电开关触手可及。 | 电机铭牌型号、额定电压与峰值电流、电源型号与限流值、线束线序照片。 | `hardware.physical_estop`、`hardware.notes[]`、`_measure_before_motion.power_and_termination` |
| 0.2 | RobStride | 断电用万用表测 `CAN_H` 与 `CAN_L` 间电阻；核查控制板（如 reCamera B4 板载 124 Ω）与末端电机的终端电阻配置。 | `CAN_H`/`CAN_L` 实测约 60 Ω（总线物理两端各 120 Ω 终端电阻）。 | 实测阻值（Ω）、终端电阻位置、CAN 线缆长度。 | `_measure_before_motion.power_and_termination` |
| 0.3 | FashionStar | 核实舵机集线板与 USB 转串口适配器电气标准（单线半双工 TTL UART 或差分 RS-485 `A`/`B`）、终端电阻/上拉偏置，以及 Linux 串口权限（`ls -l /dev/ttyUSB*`、`groups`，确认 `ModemManager` 未占用端口）。**RS-485 方向控制说明：** 所用 RS-485 适配器必须支持**硬件自动 DE/RE 方向切换**，因为 `armd` 已禁用内核 RS-485 模式（`rs485_rts_on_send`）。 | 电气标准与舵机一致（RS-485 具备自动 DE/RE）；串口设备可见、权限正常且无其他进程占用。 | 适配器芯片型号（CH340/FT232/CP2102/SC16IS752）、总线类型（TTL 或支持自动 DE/RE 的 RS-485）、设备节点路径、终端电阻或上拉阻值。 | `fashionstar.port`、`fashionstar.half_duplex.local_echo`、`_measure_before_motion.serial_port_and_baud`、`_measure_before_motion.power_and_termination` |
| 0.4 | 两款均需 | 在 mock 模式下离线校验单执行器台架配置与 6 轴整臂配置：<br>`armd --follower mock --config profiles/rebot_b601_rs_bench1.json --port 19101`<br>`armd --follower mock --config profiles/star_arm102_bench1.json --port 19102`<br>`armd --follower mock --config profiles/rebot_b601_rs.json --port 19103`<br>`armd --follower mock --config profiles/star_arm102.json --port 19104`<br>随后同时校验**两个**台架端口：<br>`curl -sf http://127.0.0.1:19101/api/v1/safety/describe`<br>`curl -sf http://127.0.0.1:19102/api/v1/safety/describe` | 两个台架 `armd` 实例（及 6 轴配置）均正常启动，配置与 URDF 校验无报错，`19101` 与 `19102` 的 `/api/v1/safety/describe` 均展示 `physical_estop: false` 与 `doc_based_unqualified` 提示。 | 两个端口的启动日志及 `/api/v1/safety/describe` 输出。 | 上电前验证 `profiles/*_bench1.json`（阶段 1–3）与 6 轴配置（阶段 4）合法性 |

---

## 阶段 1 — 只读 ID 扫描（`motor_scan`，先用单执行器台架配置）

台架单执行器调试请使用专用的**单轴台架配置**（`profiles/rebot_b601_rs_bench1.json` 与 `profiles/star_arm102_bench1.json`），以保证启动分类一致且可直接触发 `motor_scan`，同时 6 轴配置保留 6 轴护栏（待阶段 4 整臂联调再切换）。全程保持**力矩关闭**；若力矩开启或正在运动，`motor_scan` 会拒绝执行并返回 `409 MOTOR_SCAN_ARMED` 或 `409 MOTION_BUSY`。

| # | 适用范围 | 命令 / 驾驶舱操作 | 预期结果 | 需记录项 | 对应回填的配置字段 |
|---|---|---|---|---|---|
| 1.1 | RobStride | 启动 SocketCAN 并开启抓包：<br>`sudo ip link set can0 down 2>/dev/null \|\| true`<br>`sudo ip link set can0 up type can bitrate 1000000`<br>`ip -details -statistics link show can0`<br>`candump -ta can0 > /tmp/rs_scan.log` | `can0` 状态为 `ERROR-ACTIVE`，无 `BUS-OFF`、`ERROR-PASSIVE` 及收发错误计数。 | 实测波特率、`ip -details` 错误计数、电源空载电流。 | `_measure_before_motion.power_and_termination` |
| 1.2 | RobStride | **出厂默认 ID 说明：** RobStride 电机出厂默认 CAN ID 为 **`127`（`0x7F`）**。可直接用 `profiles/rebot_b601_rs_bench1.json`（`motor_id: 127`）对单颗全新出厂电机做扫描与台架测试，或先使用厂商上位机分配各轴唯一 ID（`1..6`）后再切换至 `profiles/rebot_b601_rs.json`。<br>启动 `armd --follower rebot-rs --follower-port can0 --config profiles/rebot_b601_rs_bench1.json --port 19101`。<br>在**驾驶舱 → 设置 → 电机设置 → 扫描电机身份**点击扫描，或在完成[操作员解锁](#curl-命令操作员解锁bearer-token)后执行：<br>`curl -s -H "Authorization: Bearer $TOKEN" http://127.0.0.1:19101/api/v1/commissioning/motor_scan` | 返回 HTTP `200`，`vendor: "robstride"`、`scan_kind: "robstride_type0"`、`read_only: true`、`torque_state: "unknown"`、`daemon_torque_intent: false`、`motion_admission_blocked: false`、`doc_based_unqualified: true`。电机（出厂 ID `127` 或已分配 ID）返回唯一 `uid` 及 `voltage_v`（若支持）。`candump` 仅见 `TYPE_GET_DEVICE_ID (0)` 与 `TYPE_PARAM_READ (17, 0x701C)`，无任何 `TYPE_ENABLE (3)` 或 `TYPE_MOTION_CONTROL (1)` 帧。 | 每轴 `motor_id`（出厂 `127` / 分配后 `1..6`）、`host_id`（`0xFD` 或实际值）、`uid`、电机型号（`rs-00`..`rs-06` 或 `custom`）、实测 `voltage_v` 与万用表比对、Type-17 应答延迟。 | `robstride.host_id`、`robstride.joints[].motor_id`、`robstride.joints[].model`、`robstride.joints[].supports_voltage`、`robstride.joints[].voltage_param_index` |
| 1.3 | FashionStar | 启动 `armd --follower star-arm102 --follower-port /dev/ttyUSB0 --config profiles/star_arm102_bench1.json --port 19102`（同步串口旁路抓包）。<br>在**驾驶舱 → 设置 → 电机设置 → 扫描电机身份**点击扫描，或在完成[操作员解锁](#curl-命令操作员解锁bearer-token)后执行：<br>`curl -s -H "Authorization: Bearer $TOKEN" http://127.0.0.1:19102/api/v1/commissioning/motor_scan` | 返回 HTTP `200`，`vendor: "fashionstar"`、`scan_kind: "fashionstar_ping"`、`read_only: true`、`torque_state: "unknown"`、`daemon_torque_intent: false`、`motion_admission_blocked: false`、`doc_based_unqualified: true`。舵机应答 `CMD_PING (0x01)`（`responded: true`），总线无任何力矩/角度/复位指令；若出现硬 RX 错误将立即中止发送并锁存 `motion_admission_blocked: true`。 | 实际舵机波特率（`115200` 或实测值）、每轴唯一 `servo_id`（`0..=253`，不得为 `0xFE`）、是否存在本地 TX 回显（`[0x12, 0x4C]`）、Ping 往返延迟、校验和/噪声计数。 | `fashionstar.port`、`fashionstar.baud_rate`、`fashionstar.joints[].servo_id`、`fashionstar.half_duplex.local_echo` |
| 1.4 | FashionStar | **可选只读 `model_check`（协议级白名单）：** `armd` 对 `fashionstar.model_check` 强制执行只读查询白名单——**仅允许** `CMD_PING (0x01)`（请求 0 B / 应答 0 B）、`CMD_QUERY_SERVO_ANGLE (0x0A)`（0 B / 2 B）、`CMD_QUERY_RAW_MAGNETIC (0x0C)`（0 B / 2 B）、`CMD_QUERY_STATUS (0x1E)`（0 B / 6 B）与 `CMD_BATCH_QUERY_ANGLES (0x20)`（配置 `request_payload` 为 0 B——逐轴扫描按 `build_batch_query(&[axis_id])` 以广播 ID `0xFE` 编码单轴查询 / 应答 2 B 单轴角度）。**禁止通过 `armd` 发送任何厂商写命令或未列入白名单的操作码**，非法 `cmd_id` 或载荷长度将在配置校验阶段直接报错。除非上述 5 条只读查询之一在目标舵机上提供确定性签名，否则保持默认 `model_check: null`。 | 配置校验拒绝所有白名单外 `cmd_id` 或载荷长度不符的配置；默认保持 `model_check: null`。 | 选用的白名单 `cmd_id`（或 `null`）、实测 `request_payload` 十六进制、`expected_response_content` 十六进制。 | `fashionstar.model_check`（默认 `null`） |

---

## 阶段 2 — 台架单执行器固定测试（外部厂商工具 + `armd` 台架配置）

将**单颗执行器**牢靠夹紧在台架治具上，**输出轴/舵盘空载**，使用限流台式电源供电，全程记录带时间戳的原始总线报文。

> **重要提示（`armd` 不用于发送原始帧）：** 下述原始 CAN / 串口帧测试必须使用**外部厂商 PC 工具**（**RobStride 官方调试上位机**或 **FashionStar 串口调试助手**，或在停止 `armd` 后的独立 Linux 台架上使用 `cansend`），**不得**通过 `armd` 注入原始帧。阶段 2 中运行 `armd` 时请使用单轴台架配置（`profiles/rebot_b601_rs_bench1.json` / `profiles/star_arm102_bench1.json`），台架模式仅放行上电/断电、停止/急停、`motor_scan` 及单关节慢速小步点动（`speed_scale <= 0.1`、`\|Δq\| <= 0.1 rad`）。

| # | 适用范围 | 工具与操作（含厂商工具原始帧十六进制） | 预期结果 | 需记录项 | 对应回填的配置字段 |
|---|---|---|---|---|---|
| 2.1 | RobStride | **外部厂商工具（RobStride 官方调试上位机或台架 `cansend`，停掉 `armd`）**并保持 `candump -ta can0` 录包：<br>对出厂电机 ID `127`（`0x7F`，主机 `0xFD`；若已改号为 ID 1 则将末字节 `7F` 改为 `01`）依次发送 `TYPE_ENABLE (3)`（`0300FD7F#0000000000000000`）、`TYPE_STOP (4)`（`0400FD7F#0000000000000000`）与清故障 `TYPE_STOP data[0]=1`（`0400FD7F#0100000000000000`）。 | Type 3 后电机正常锁轴，Type 4 后平稳释放无异常跳动；`TYPE_STOP (data[0]=1)` 清除故障并确保关扭。 | 原始 CAN 抓包：核实 Type-2 第 23..22 位（`mode_status`：`Reset`/`Calibration`/`Motor`）是否在 Type 3/4 后确定性反映真实力矩通断，以及 Type-21（`0x15`）故障是否随之清除。 | 解除 `doc_based_unqualified`（`TorqueOutcome`/`TorqueReg`）的必需证据；未验证前不修改状态 |
| 2.2 | RobStride | **外部厂商工具（RobStride 官方调试上位机）**或 **`armd` 加载 `profiles/rebot_b601_rs_bench1.json`**：<br>发送低增益、小幅度运动指令（小 `kp`、小 `kd`、`t_ff = 0`、`Δq = ±0.1 rad`）。在 `armd` 中可使用**驾驶舱**（速度档位自动切换为 **`5%` / `10%`**，默认 **`5%`** → `speed_scale = 0.05`；`10%` → `0.1`）或[WebSocket `/api/v1/motion/jog` 脚本](#通过驾驶舱或-websocket-执行单关节台架点动)（`speed_scale <= 0.1`、`\|Δq\| <= 0.1 rad`），对照实体量角器与温度计核验位置、速度、力矩与 `mos_temperature`（`0.1 °C`）缩放。 | 电机轴平滑转动对应角度；Type-2 解码出的位置、速度、力矩与温度与实测一致。 | 实测 `p_min/max`、`v_min/max`、`t_min/max`、`kp_min/max`、`kd_min/max`、保守 `default_kp`/`default_kd`，以及是否需要非 MIT 模式（未实测前保持 `control_mode: "impedance"`）。 | `robstride.default_kp`、`robstride.default_kd`、`robstride.joints[].limits` |
| 2.3 | RobStride | **外部厂商工具（RobStride 官方调试上位机，停掉 `armd`）**：<br>在台式电源上诱发可控轻微故障（如欠压），观察 Type-2（第 21..16 位 `fault_flags`）与 Type-21（`0x15` 详细故障/告警位）帧；测试 `PARAM_VBUS (0x701C)`（ID `127`/`0x7F`：`1100FD7F#1C70000000000000`，ID `1` 则为 `1100FD01#...`）轮询间隔。 | 故障位解码与实测一致，无未识别的 `unknown_bit_<n>`；`0x701C` 回读不挤占 Type-2 反馈带宽。 | 实机固件的 Type-2 与 Type-21 位定义及上报频率、`0x701C` 误差与延迟。 | `robstride.joints[].supports_voltage`、`robstride.joints[].voltage_param_index` |
| 2.4 | FashionStar | **外部厂商工具（FashionStar 串口调试助手，停掉 `armd`）**在真实 USB-UART / RS-485 适配器上：<br>抓取 `CMD_PING`（`12 4C 01 01 01 61`）、`CMD_QUERY_SERVO_ANGLE`（`12 4C 0A 01 01 6A`）、`CMD_QUERY_RAW_MAGNETIC`（`12 4C 0C 01 01 6C`）、`CMD_QUERY_STATUS`（`12 4C 1E 01 01 7E`）、`CMD_BATCH_QUERY_ANGLES`（`12 4C 20 02 FE 01 7F`）带时间戳收发波形；发送截断前缀（`12 4C 0A`）测舵机解析器复位静默时间。 | 半双工收发无冲突，截断前缀后等待静默窗口即可恢复正常通信而不损坏下一帧。 | 实测 `tx_fifo_allowance`、`rx_fifo_drain_allowance`（留意 FTDI 默认 16 ms 与低延迟 1–2 ms 差异）、最坏 `reply_wire_window`、`device_parser_reset_quiet`、`rx_to_tx_turnaround`、`local_echo`。 | `fashionstar.half_duplex.{tx_fifo_allowance, rx_fifo_drain_allowance, reply_wire_window, device_parser_reset_quiet, rx_to_tx_turnaround, local_echo}` |
| 2.5 | FashionStar | **外部厂商工具（FashionStar 串口调试助手，停掉 `armd`）**：<br>发送 `CMD_SET_TORQUE` 开（`12 4C 1A 02 01 01 7C`）与关（`12 4C 1A 02 01 00 7B`），前后抓取 `CMD_QUERY_STATUS`（`12 4C 1E 01 01 7E`）；在台式电源上诱发可控欠压/堵转观察 `status` 字节变化。 | `01` 锁轴、`00` 松轴；`0x1E` 返回准确 `voltage_v`（mV）、`temperature_c`（°C）、`current_ma`（mA）及 `status` 字节。 | 使能/失能及故障前后的原始 `0x1E` 字节；确认是否存在可因果证明力矩通断的标志位；记录全部故障/复位位掩码与欠压阈值。 | `fashionstar.status_poll.status_bits.{fault_mask, overvoltage_mask, undervoltage_mask, overtemp_mask, overcurrent_mask, stall_mask, power_reset_mask, brownout_voltage_v}` |
| 2.6 | FashionStar | **外部厂商工具（FashionStar 串口调试助手）**或 **`armd` 加载 `profiles/star_arm102_bench1.json`**：<br>**注意——`CMD_SET_SERVO_ANGLE (0x08)` 为绝对角度指令（有符号 `i16`，单位 0.1°），并非相对增量：** 必须先发送 `CMD_QUERY_SERVO_ANGLE (0x0A)`（`12 4C 0A 01 01 6A`）读取当前角度，再下发 `当前角 ± 5°`（`current_tenth_deg ± 50`、500 ms、功率 1000；例如当前角为 `0.0°` 时，`+5.0°` = `50` 对应 `12 4C 08 07 01 32 00 F4 01 E8 03 80`）。在 `armd` 中使用**驾驶舱**（`5%` / `10%` 台架档位，默认 `5%` → `speed_scale = 0.05`）或[WebSocket `/api/v1/motion/jog` 脚本](#通过驾驶舱或-websocket-执行单关节台架点动)（`speed_scale <= 0.1`、`\|Δq\| <= 0.1 rad`）。对比 `power = 0` 与非零值；检查 `0x08`/`0x1A` 是否有应答帧；测试 `0x1E` 混合轮询带宽。 | 舵盘基于读出的当前角平稳转动 ±5°（不会突然大角度回转至绝对零点），`0x0A` 回读角度与实测吻合，混合轮询不丢帧。 | `0x08`/`0x1A` 是否返回 ACK（`expect_reply_on_set_commands`）、`power = 0` 与 `power = 1000` 实机语义、每轴安全 `interval_ms`/`power_limit`、可承受的 `poll_interval` 与 `telemetry_max_age`。 | `fashionstar.half_duplex.expect_reply_on_set_commands`、`fashionstar.joints[].{interval_ms, power_limit}`、`control_mode[].limits.{interval_ms, power_limit}`、`fashionstar.status_poll.{poll_interval, telemetry_max_age}` |

---

## 阶段 3 — 断链、看门狗、故障注入与掉电重启（台架配置 + 厂商工具）

仍在**台架单执行器（空载固定）**状态下执行：`armd` 断链/容错测试使用 `profiles/rebot_b601_rs_bench1.json` / `profiles/star_arm102_bench1.json`，原始帧寄存器/置零测试使用**外部厂商 PC 工具**（停掉 `armd`）。

| # | 适用范围 | 工具与操作 | 预期结果 | 需记录项 | 对应回填的配置字段 |
|---|---|---|---|---|---|
| 3.1 | RobStride | （a）在 `armd` 加载 `profiles/rebot_b601_rs_bench1.json` 使能状态下断开 `can0`/暂停主机发送，观察 `armd` 断链检出。<br>（b）**外部厂商工具（RobStride 官方调试上位机，停掉 `armd`）：** 通过 `TYPE_PARAM_READ (17)`（`1100FD01#<idx_lo><idx_hi>000000000000`）核查候选 CAN 超时/看门狗参数索引。 | 明确断链后电机是自由滑行、刹车还是持续保持；`armd` 检测到反馈超时/断链并锁存故障。 | 看门狗参数 `param_index`、原始单位/值（`expected_raw`）、超时时间、超时后力矩状态及掉电后是否需 `TYPE_SAVE_PARAMS (22)`。未验证前保持 `restore_enabled: false`。 | `robstride.watchdog.{param_index, expected_raw, restore_enabled}` |
| 3.2 | RobStride | **外部厂商工具（RobStride 官方调试上位机，停掉 `armd`）：**<br>力矩关闭下记录原始位置，发送 `TYPE_SET_ZERO (6)`（`0600FD01#0100000000000000`），分别测不带与带 `TYPE_SAVE_PARAMS (22)`（`1600FD01#0102030405060708`），断电重启后再读位置；再在 `armd`（`rebot_b601_rs_bench1.json`）使能状态下制造台架电源欠压/断电重启，确认 `Motor -> Reset` 检测生效。 | 明确 `TYPE_SET_ZERO` 掉电是否保持以及 `zero_sta`/`mechPos` 回读是否稳定；`motor_id` 掉电保持。 | 置零前、置零后、掉电重启后的原始角度（带/不带 Type 22）；掉电时的 `reset_detected_mask` 记录。 | 解除 `HW_ZERO_UNVERIFIED`（`motor_zero_support()` 代码门禁）所需证据 |
| 3.3 | FashionStar | 在 `armd` 加载 `profiles/star_arm102_bench1.json` 使能状态下：（a）断开总线；（b）传输中途拔掉 USB 串口；（c）制造欠压或断电重启后重连。**USB 重插后必须重启 `armd`：** `armd` **不支持** USB 串口（或 USB-CAN）热重开——物理重插 USB 后，须**重启 `armd`** 并重新执行干净的 `motor_scan`。 | `armd` 对 `EIO`/`ENXIO`/短写 fail-closed（`DirtyPartialTx`）直至破坏性恢复完成；断链锁存故障；USB 重插并重启 `armd` 后恢复正常扫描与通信，不接受陈旧或残缺帧。 | 串口静默时舵机行为（保持/释力/超时）、插拔后重启恢复流程、掉电复位位 `power_reset_mask`/`brownout_voltage_v` 触发情况，以及 `servo_id`/`baud_rate`/`zero_offset` 掉电持久性。 | `fashionstar.status_poll.status_bits.{power_reset_mask, brownout_voltage_v}`、`fashionstar.half_duplex.device_parser_reset_quiet` |

---

## 阶段 4 — 整臂联调：断力矩测量与台架模式慢速单轴运动

仅在**全部 6 颗执行器通过阶段 1–3**、整臂固定于稳固底座、工作区清空、已在折叠停靠位下方（**运动包络之外**）备妥**刚性机械支架/缓冲承托治具**且物理断电开关位于包络外触手可及处时进入本阶段。此时切换回 **6 轴配置**（`profiles/rebot_b601_rs.json` / `profiles/star_arm102.json`）。

| # | 适用范围 | 命令 / 驾驶舱操作 | 预期结果 | 需记录项 | 对应回填的配置字段 |
|---|---|---|---|---|---|
| 4.1 | 两款均需 | **必须物理切断电机动力电源（motor power OFF）**后方可人工接触或扳动机械臂——**严禁**在电机通电状态下手动扫程，也**不得**仅凭软件“力矩关闭”判断无力矩（`doc_based_unqualified` 期间两款适配器均报告 `torque_state: "unknown"`，无法因果证明电机已释力）。在电机动力电源断开下逐轴摆至行程端，人员撤出运动包络后再上电，待机械臂与遥测稳定后读取**实时回读角度**（`GET /api/v1/observation` 中 `feedback_valid: true` 且 `feedback_age_ms` 新鲜的 `positions`，或驾驶舱实时关节读数）——**严禁**使用缓存的 `motor_scan` 角度记录限位。 | 稳定后 6 轴**实时**读数连续有限，无丢帧或跳变；电机动力通电期间全程无人员接触机械臂。 | 基于稳定后实时回读的每轴机械硬限位（rad）、内缩后的保守软限位 `min_position`/`max_position`、各电机正转方向与 URDF `<axis>` 的对应关系。 | `limits[].{min_position, max_position, max_velocity, max_acceleration}`、`planned_max_velocity`、`chain.joints[].sign` |
| 4.2 | 两款均需 | 在**电机动力电源物理断开**状态下将机械臂摆至文档定义的机械零位姿态，所有人员撤出运动包络后再上电，待稳定后读取**实时**各轴电机原始角（`GET /api/v1/observation` 新鲜反馈——**严禁**使用缓存的 `motor_scan` 角度）。可配置 `zero_reference` 后在**驾驶舱 → 设置 → 电机设置 → 软件零位标定**执行零位标定（该流程通过持有租约的 **WebSocket** 校准指令 `/api/v1/calibration/motor_zero` 发送 `{"joints": [1,2,3,4,5,6], "method": "software"}`；**不存在 REST 置零接口**）。 | 机械零位稳定后实时校准关节角接近 `0.0 rad`，软件零位写入 `calibration.json` 持久生效（可通过 WS `/api/v1/calibration/joint_zero/restore` 回退）。 | 机械零位稳定后实时回读的各轴原始角、FashionStar 磁编码器中点（`0..4095`）、目标 `home_positions`。 | `chain.joints[].offset_rad`、`home_positions`、`zero_reference`、`fashionstar.joints[].zero_offset` |
| 4.3 | 两款均需 | 实测末端包络、底座净空、桌面高度（`floor_z_m`）、各连杆长度、关节原点/轴向、连杆质量/质心及折叠停靠位（断力矩验证机械臂在机械限位或包络外机械支架上停靠稳定且支撑力矩低）。 | 所有几何与惯量均来自实机测量（无占位值）。B601-RS 需核对 `assets/ReBot_Arm_RS.urdf` 与 `rs_arm.xml` 的质量差异；Star ARM102 需替换 `star_arm102.placeholder.urdf` 中全部 `MEASURE BEFORE MOTION` 字段并计算 `sha256sum`。 | 实测 URDF 及 `sha256sum`、工作空间盒/桌面/臂展、`check_points_end_m`、`link_capsules`、`self_collision_pairs`、折叠 `resting_pose` 与容差。 | `urdf`、`urdf_sha256`、`kinematics`、`gravity_model`、`chain`、`workspace.*`、`link_capsules`、`self_collision_pairs`、`resting_pose` |
| 4.4 | 两款均需 | 用 mock 模式离线校验更新后的 6 轴配置：<br>`armd --follower mock --config <measured-profile.json> --port 19101`<br>再连接真机启动 `armd`（所有人员**撤出运动包络**，操作员守在物理断电开关旁），查询 `GET /api/v1/owner/status` 与 `GET /api/v1/safety/describe`。 | mock 校验零报错；真机 `armd` 报告 `effective_owner: "executor"`、已加载目标 `profile_id`、`hardware.doc_based_unqualified: true` 与 `hardware.bench_only_mode.active: true`。 | `/api/v1/owner/status` 与 `/api/v1/safety/describe` 返回内容。 | 确认更新后的 6 轴配置可在实时执行器正常加载 |
| 4.5 | 两款均需 | 确认所有人员位于运动包络之外、操作员手放物理断电开关上，先执行一次完整干净的 `motor_scan` 再使能；使用**驾驶舱**（`5%` / `10%` 台架档位，默认 `5%` → `speed_scale = 0.05`；长按流式 WS `servo` 在台架模式下会被 `ADAPTER_UNQUALIFIED` 拒绝）或[WebSocket `/api/v1/motion/jog` 脚本](#通过驾驶舱或-websocket-执行单关节台架点动)（`speed_scale <= 0.1`，FashionStar 单步 `<= 0.05 rad`，RobStride `<= 0.1 rad`）**每次仅移动单轴**，等待当前轴实测速度降至静止容差（默认 `0.01 rad/s`）以下后再点动下一轴。核实笛卡尔点动、回零、收纳及重叠 J1/J2 点动均返回 `ADAPTER_UNQUALIFIED`。 | 每轴按预期 URDF 方向平稳移动，位置跟随误差在容差内，总线电压与电机温度正常；台架模式禁止项与重叠多轴点动均返回 `ADAPTER_UNQUALIFIED`。 | 各轴指令角与实测角、跟随误差、方向复核（`+1.0`/`-1.0`）、带载电压跌落与温升。 | 终验 `limits[]`、`chain.joints[].sign`、`robstride.default_kp/kd`、`fashionstar.joints[].{interval_ms, power_limit}` |

---

## 阶段 5 — 物理断电、软件停止/急停、机械支架承托与释放

> **首要台架急停手段 = 物理切断电机动力电源：** 随仓配置均声明 `hardware.physical_estop = false`——驾驶舱急停与 `POST /api/v1/safety/e_stop` 均为**软件急停**，依赖主机软件与总线链路。台架调试时的**首要急停手段是直接断开运动包络之外的物理电机供电开关/断路器**。

**严禁**任何人员将手或身体部位伸入通电机械臂的运动包络内人工扶托或接住机械臂。在测试物理断电、关扭、`Park`、`Release` 或关闭 `armd` 前，必须在折叠位下方、**运动包络之外**摆放**刚性机械支架/缓冲承托治具**，且在物理切断机械臂主电源前，所有人员须保持在运动包络之外。

| # | 适用范围 | 命令 / 驾驶舱操作 | 预期结果 | 需记录项 | 对应回填的配置字段 |
|---|---|---|---|---|---|
| 5.1 | 两款均需 | **物理切断电机动力电源（首要急停手段——最先验证）：** 在折叠位下方就位机械支架且全部人员撤出运动包络后，发起单轴慢速台架点动（驾驶舱 `5%` / `10%` 档位或 WS 点动），随后**直接切断包络之外的电机动力电源开关/断路器**。 | 电机驱动供电无条件立即切断（不依赖软件或总线）；机械臂平稳落于机械支架无坠落风险；`armd` 锁存断链/反馈故障而不静默继续。 | 物理断电响应表现、支架承托稳定性及断电后 `armd` 故障日志。 | 验证首要物理急停链路（针对 `hardware.physical_estop: false` 的硬缓解措施） |
| 5.2 | 两款均需 | 在单轴慢速台架点动（驾驶舱 **`5%` / `10%`** 档位 → `speed_scale <= 0.1`、`\|Δq\| <= 0.1 rad`，或 WS 点动）过程中，点击**驾驶舱 → 停止**（WebSocket 指令 `/api/v1/motion/stop`；注意 `/api/v1/motion/stop` 仅为 WebSocket 指令，无 REST POST 路由）。 | 机械臂平稳减速并保持当前位置，无过冲或误报故障。 | 制动距离/时间及保持位置稳定性。 | 验证 `limits[].max_acceleration` |
| 5.3 | 两款均需 | 在单轴慢速台架点动过程中，测试**软件急停**：点击**驾驶舱 → 急停**，或调用无需租约的 REST 急停接口：<br>`curl -sf -X POST -H "Authorization: Bearer $TOKEN" http://127.0.0.1:19101/api/v1/safety/e_stop`<br>验证后续运动指令被拒绝，再点击**驾驶舱 → 清除故障**（持有租约的 WebSocket 指令 `/api/v1/safety/clear_fault`）。 | 机械臂立即停止并锁存 `EStop`；显式清除前拒绝一切运动；清除瞬间无跳动。 | 软件急停响应延迟、急停与清除期间的总线日志、清除后状态。 | 验证软件急停（`POST /api/v1/safety/e_stop`）与清故障路径 |
| 5.4 | 两款均需 | 在折叠位下方（运动包络之外）就位机械支架并保持人员远离包络。确认 `doc_based_unqualified` 期间 `Park` 被拒绝并返回 `ADAPTER_UNQUALIFIED`（且 `resting_pose: null` 时自动关扭同时被拒绝并返回 `ARM_NOT_AT_RESTING_POSE`/`TORQUE_OFF_WOULD_DROP`）。通过单关节慢速点动将机械臂轻落至机械支架上方，随后测试**关闭力矩**与 **SAFE-HOLD 释放 / 停止 `armd`**。FashionStar 在完成阶段 6 证据前保持 `hold_cadence_blocks_release = true`（禁止 SAFE-HOLD 自动释放）。 | 机械臂平稳落于机械支架，关扭及断电无坠落；未认证状态下 `Park` 与 `Release` 门禁保持 fail-closed 拒绝。 | 停靠位实测偏差、机械支架处支撑力矩/电流，确认全程无人员进入运动包络。 | `resting_pose`（各轴角度、容差及支撑力矩/负载上限） |

---

## 阶段 6 — 解除 `doc_based_unqualified` 所需的实机证据

在归档以下全部台架与整臂实测证据并通过评审前，**不得**移除 `doc_based_unqualified` 标记，也不得解除台架模式（`ADAPTER_UNQUALIFIED`）门禁或修改 `enable_state()`、`TorqueOutcome`、`hold_cadence_blocks_release()`、`watchdog.restore_enabled` 或 `motor_zero_support()` 的保守状态：

### 通用证据要求（RobStride 与 FashionStar 均需）

1. **因果力矩状态证据**：带时间戳的总线抓包（`candump` 或串口旁路录包），证明存在可归因到硬件的确定性反馈信号，能在使能、失能、故障与掉电重启后可靠区分“有扭矩”与“无扭矩”（变更 `TorqueReg::Unknown` / `TorqueOutcome::Unconfirmed` / `EnableState::Unknown` / `motor_scan` `torque_state: "unknown"` 的前置条件）。
2. **故障与断链证据**：实测故障触发、故障清除（确认无意外运动）、断链/静默响应及重连恢复记录。
3. **完整实测 Profile**：全部 `_measure_before_motion` 占位项已替换为实机数据（`limits[]`、`chain.joints[].sign`、`offset_rad`/`zero_offset`、`home_positions`、`workspace`、实测 URDF 与 `urdf_sha256`、`resting_pose`），且通过 `--follower mock` 校验与整臂阶段 4–5 验证。
4. **Stop / E-Stop / 机械支架承托释放证据**：实机日志与观测曲线，确认 WebSocket Stop 保持、`POST /api/v1/safety/e_stop` 停机清障及机械支架承托下关扭/停机无坠落（全程无人员进入运动包络）。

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
- 实测采集白名单内只读 `FashionStarModelCheckConfig` 指令与期望应答字节（或明确决策保持默认 `model_check: null` 仅 Ping 发现）。
- 产出完整实测 Star ARM102 URDF（替换 `star_arm102.placeholder.urdf`），并补齐 `urdf_sha256`、`kinematics`、`gravity_model`、`workspace` 与 `resting_pose`。
