# reCamera SO-ARM101 kit: bring-up, qualification, results

English and Chinese (中文在各节英文之后). Bench facts are from 2026-12-01 on one unit.
Status: qualification.

## Bring-up

1. Check wiring and power: [../hardware/](../hardware/README.md). A dedicated supply is required
   before publication; specification TBD (to be supplied).
2. Install the `rebot-teleop` deb (see the [B601-DM kit](../../recamera-b601dm/README.md)).
3. Set `arm.follower_model` to `so-arm101` and `arm.serial_port` to `/dev/ttySC0` in
   `/userdata/local/apps/rebot-teleop.config.json`.
4. Calibrate the servo limits: [../calibration/](../calibration/README.md).
5. For a supervised run, start armd with `--feetech-qualification` (or
   `ARMD_FEETECH_QUALIFICATION=1`) from a build that contains it. The arm has no physical E-stop.

### 启动步骤

1. 检查接线与供电：[../hardware/](../hardware/README.md)。发布前需要专用电源，规格待补充。
2. 安装 `rebot-teleop` deb（见 [B601-DM 套件](../../recamera-b601dm/README.md)）。
3. 在 `/userdata/local/apps/rebot-teleop.config.json` 中将 `arm.follower_model` 设为 `so-arm101`，`arm.serial_port` 设为 `/dev/ttySC0`。
4. 标定舵机限位：[../calibration/](../calibration/README.md)。
5. 受监督运行时，用包含该入口的 armd 构建，加 `--feetech-qualification`（或 `ARMD_FEETECH_QUALIFICATION=1`）启动。机械臂没有物理急停。

## Measured on the bench (2026-12-01)

| Item | Result |
|---|---|
| Serial path | `/dev/ttySC0` (SC16IS752 on `spi0.1`), 1 Mbps, RS485 RTS-on-send half-duplex |
| Servos | 6 STS3215 answering, IDs 1-6, J6 = gripper |
| Reads with vision on | above about 64 bytes: bytes lost; 62 bytes or less: clean |
| Power during test | USB servo controller board, 4.9 V |

Not measured: control rate over time, intermediate read lengths, other workloads, payload,
accuracy, repeatability, grasp success, eye-in-hand calibration.

### 台架测量结果（2026-12-01）

| 项目 | 结果 |
|---|---|
| 串口通路 | `/dev/ttySC0`（`spi0.1` 上的 SC16IS752），1 Mbps，RS485 发送时拉 RTS 的半双工 |
| 舵机 | 6 个 STS3215 应答，ID 1-6，J6 为夹爪 |
| 开启视觉时的读取 | 超过约 64 字节：丢字节；62 字节及以下：正常 |
| 测试时供电 | USB 舵机控制板，4.9 V |

未测量：持续控制频率、中间读取长度、其他负载、负载能力、精度、重复性、抓取成功率、手眼标定。

## Pending facts

BOM part numbers, 5 V servo variant confirmation, power supply specification and wiring, board
revision, design files and licence, camera mount CAD and licence, camera calibration values: all
TBD (to be supplied).

### 待补充信息

BOM 料号、5 V 舵机型号确认、电源规格与接线、底板版本与设计文件及许可证、相机支架 CAD 及许可证、相机标定值：均待补充。
