# rebot-teleop / rebot-armd 1.6.8 发布说明

[English](release_notes_1.6.8.md)

面向 Seeed reCamera（SG2002）的 `rebot-armd`，随 `rebot-teleop` 软件包发布。继 1.6.7 之后。

2026-12-18 发布。标签 `v1.6.8` 位于添加本说明的 commit；发布二进制由 `5805fd45` 构建（该说明 commit 只改动这两个文件）。

**1.6.8 最终构建未在任何机械臂上测试。** B601-DM 测试机装的是预发布构建（`1.6.8~dev2.a2603e1f`；其 `armd` 二进制与 `1.6.8~dev3` 相同，均由 `a2603e1f` 构建；发布 commit `5805fd45` 只改版本号），但本周期内电机在 CAN 总线上没有应答，因此没有测试任何 B601-DM 运动。最终构建时 SO-ARM101 测试机无法连接。除非某行写明设备、构建和日期，以下结果均为主机、mock 或仿真结果。

## 资产

| 文件 | 说明 |
|---|---|
| `rebot-teleop_1.6.8_riscv64.deb` | reCamera 软件包（`armd`、`rebot-vision`、视觉模型、RobStride 与 FashionStar 套件）。用 `opkg install` 或在 reCamera 控制台安装。 |
| `armd-1.6.8-riscv64-musl` | 单独的 `armd` 二进制。 |
| `rebot-vision-1.6.8-riscv64` | 单独的视觉二进制。 |
| `SHA256SUMS` | 以上文件的校验和。 |

SDK：`rebot-companion` `main` 的 `516144f`，随 deb 安装在 `/usr/share/rebot-teleop/python`（见“SDK”）。

SHA256SUMS：

```
dc64e222fecf12a40848546267a640280585db66fb8a5b8e20a824d346b48e7b  armd-1.6.8-riscv64-musl
efc1b4eb79042c1549b9ff0991f841c8154604f3315bb7c508fbe242a4ef806a  rebot-teleop_1.6.8_riscv64.deb
2ff1a266a34615a86e5396648ff4ffacc440dcb1ad663a700eed6daf9d8a057b  rebot-vision-1.6.8-riscv64
```

## 新增与修复

### 操作员 PIN 启动开关

- 控制台新增设置 **需要操作员 PIN**（`security.operator_auth`，位于操作员权限分组，默认 `on`）。设为 `off` 时，启动脚本（K92）以 `--no-operator-auth` 启动 `armd`，不向 `armd` 传递 PIN，并向 stdout 和 syslog 输出一条警告：“Operator PIN is off (security.operator_auth); anyone on the network can calibrate, save poses and reset an E-stop. Turn it on before deployment.”
- PIN 关闭时，重力补偿、标定、识别、保存点位和复位急停都不需要 PIN。该设置仅用于本地调试，重启本应用后生效。取值 `false`、`"false"`、`"False"`、`0`、`"0"`、`"off"` 表示关闭；其他值或缺少该键时仍要求 PIN。
- 机械臂无应答（电机未上电）时也会响应 `GET /api/v1/auth/status`；修复前它返回 `503 ARM_SILENT`，客户端无法判断是否需要 PIN。解锁和锁定在机械臂无应答时仍不可用。
- K92 在启动 `armd` 及其同级进程之前，从环境中移除继承来的 `OPERATOR_PIN` / `ARMD_OPERATOR_PIN`；读取 `ip link` 统计的子进程不再拿到操作员凭据。
- 驾驶舱没有显示 PIN 已关闭的标识（见“已知问题”）。

### 相机画面方向 0° / 180°

以下为摘要；完整规则、迁移和降级说明见下文“相机画面方向：详细说明”。

- 「设置 › 相机画面方向」把相机画面设为 0° 或 180°（相机倒装时）。`armd` 写入 `/userdata/local/camera.conf`，只重启 `rebot-vision`，机械臂保持使能。reCamera 控制台的 rebot-teleop 设置里有同一项（相机分组，画面旋转）。
- 相机标定只在采集时的画面方向下有效。`armd` 随标定记录该方向（`calibration.json` 的 `orientation`）。
- 已存另一方向的标定时，在驾驶舱转动画面会在用户确认后先移除（归档）相机标定（`409 CALIBRATION_WOULD_BE_RETIRED`，随后 WS `/api/v1/calibration/retire`，参数 `{"confirm":true}`）。运动学修正、关节零点和 MIT 鉴定保留。备份可用 WS `/api/v1/calibration/restore` 恢复。
- 在别处（reCamera 控制台）转动画面后，抓取、测量和相机坐标系移动以 `CALIBRATION_ORIENTATION_MISMATCH` 拒绝，直到重新标定或把画面转回。
- 带图像框（`box_norm`、`target.box_norm`）的请求必须带上该框来源检测的 `generation`（`{instance_id, frame_seq}`），否则返回 `409 CAMERA_GENERATION_REQUIRED`。随包 SDK 会从检测结果中带上该字段。
- 本版本之前保存的数据在第一次启动时迁移一次：画面为 0° 时记为 0°；画面为 180° 时方向保持未知，需要重新标定。
- 接口：`GET`/`POST /api/v1/vision/orientation`、`POST /api/v1/vision/orientation/restart`，观测字段 `camera_orientation`，观测和 schema 字段 `calibration_revision`，能力 `camera_orientation`（版本 1）。安装包以 `ARMD_CAMERA_ORIENTATION=on` 启动 `armd` 和 `rebot-vision`。

### 抓取：单次抓取的闭合力矩上限

- `/api/v1/action/grasp` 接受 `close_torque_nm`：本次抓取（含重新夹持）的闭合力矩上限，单位 N·m。俯抓和自适应抓取接受工具 `holding_torque_nm` 至 `max_close_torque_nm` 之间的值，含两端。省略或传 `null` 时沿用工具配置；吸盘和未配置闭合上限的工具拒绝该字段。请求不改动已存配置。改编自贡献者 PR #8（@mjq2020）。
- 该上限同样作用于抓取前的闭合方向预张开夹爪动作（最初实现对该动作只用配置上限，B601-DM 为 1.0 N·m）。张开动作保持配置上限，避免张开时触发较低的上限。
- 软件根据实测力矩响应，接触峰值可能超过上限。

### 抓取策略插件

- 在现有规划器之上新增内部抓取策略注册表（`GraspStrategyPlugin`、`StrategyRegistry`）；公开 Rust API 和接口格式不变，请求未注册的规划器会被拒绝（PR #10，共同作者 @mjq2020）。
- 发布包注册 `top_down` 和 `adaptive`。`ibvs_mask`（掩码伺服）只存在于启用 `ibvs-mask` Cargo feature 的构建中，且只在仿真 follower 上运行；deb 中没有。
- SDK 与 MCP（companion PR #1，作者 @mjq2020，另含接口约定修复）：`Arm` 和 MCP 抓取工具支持抓取策略与插件参数。SDK 把声明的名称 `top_down` 以接口策略 `legacy` 发送。只给点（`point_norm`，没有框）的抓取，在 `armd` 未声明 `ibvs_mask` 时由 SDK 拒绝；SDK 不再为它合成框和标签。

### 残差策略（关节空间）

- 策略包可带 `residual` 一节：第二个 RMLP 模型，其输出经缩放、按轴限幅（`max_residual`）后加到基础策略的动作上。要求：动作空间为 `joint_positions`，`chunking.chunk_size` 为 1，两个模型都是 RMLP。`input_includes_base_action` 决定残差模型是否同时接收基础动作。
- 策略包摘要依次覆盖 `policy.json`、基础模型和残差模型（3 项）；单模型策略包保持 2 项摘要。加载任何权重之前，按 RMLP 上限检查两个模型的参数量和乘加次数之和。
- 任一模型输出非有限值时以 `NON_FINITE` 停止运行，不写入目标；预热输出非有限值时，WS 启动以 `NON_FINITE` 拒绝。
- 策略观测和 `policy_stats` 带 `residual_enabled`（为 false 时省略）。
- Companion：`rmlp_export` 支持导出和上传残差模型对；PC 端运行器使用相同校验和 3 项摘要；SDK 提供 `policy_stats.residual_enabled` 以及 `NON_FINITE`、`POLICY_TOO_LARGE` 的提示。`armd` 与 companion 之间用同一个 golden fixture 做逐字节比对。
- 本周期未测量残差模型对在 SG2002 上的耗时。

### RT、CAN 与租约修复（PR #9，共同作者 @mjq2020）

- Damiao：清除故障的探测在空闲停止的周期之间保留；CAN TX 引擎把 release 截止时间与帧过期分开检查。
- 新增可选 profile 键 `tx_frame_max_age_ms`（45 至 500 ms，默认 45 ms）：Damiao TX 队列中帧的最大存活时间。`CAN_TX_STALLED` 的周期数由它推导（默认值、50 Hz 下为 4 个周期）。
- 租约续期：只有有效租约（未过期、未被隔离）才会更新心跳和获取时间。
- 环形缓冲已满时，看门狗停放规划有保护；看门狗停放和 WebSocket 断开会写日志。

### 源码中仅限仿真或已禁用的功能

- 吸盘抓取与放置，以及按点的柔顺桌面余量（贡献者 PR #7，@Love4yzp）已合入。它们只在连接了外部工具 I/O 运行时才声明；本版本工具 I/O 仍禁用（`disabled_in_release`），因此吸盘抓取和放置请求在任何运动之前被拒绝。
- `ibvs_mask` 的掩码跟踪（有界跟踪、运动稳定和开口检查）以及驾驶舱“整理桌面（tidy）”流程，改编自 PR #8（@mjq2020）。两者只在仿真驱动且仿真能力匹配时可用。

### 其他改动

- `rebot-vision`：支持量化分割模型输出，并校验张量缓冲和掩码分数的边界（改编自 PR #8）。
- 标定备份完整写入后才发布；恢复时拒绝损坏的输入；相机和关节零点备份在发布或恢复之前校验。无效的标定 WS 命令在改动任何状态之前被拒绝。
- 夹爪零位检查：检查期间反馈停滞时判定失败，不再继续采样或跳过一次 release。
- WebSocket：按连接脱敏之后，终止诊断重新与其动作对应。
- 无法整体加载的 `grasp_setup.json` 保留可用字段并记录被丢弃的字段（1.6.7 整体退回配置预设）。

### 内部

- `rest.rs` 拆分为多个模块（1546 行降到 768 行；仅移动代码）；`policy_runtime` 的 manifest 和 runner 拆分为模块（仅移动代码）。
- 准入、工作空间和租约准入路径共用；多个订阅者共用同一份观测副本；诊断批次存储复用。
- 修复 debug 构建中电机零点调试的栈溢出（配置分发 future 改为 boxed）。
- 测试稳定性：调试、Damiao enable、租约过期和看门狗测试改用 MockClock 或 CPU 上的锁持有检查，不再用墙钟上限；新增确定性的仿真回归框架。

## SDK

`rebot-companion` `main` 的 `516144f`，随 deb 附带（1.6.7 附带 `2eae981`）。改动：

- 关节运动和 `home` 在 `armd` 规划的时长（应答中的 `expected_duration_s`）长于请求时长时按规划时长等待，`armd` 因速度上限拉长的运动不再以 `MOTION_TIMEOUT` 结束。
- 相机 generation：`parse_detections` 保留提供图像框的那层数据中的 `instance_id` 和 `frame_seq`；抓取、抓取试算、`grasp_search` 和多视角测量在请求体根部发送 `generation`；手工构造的框用关键字参数 `generation=`。显式 generation 与检测结果冲突时抛出 `ValueError`。MCP `detect` 和 `snapshot_annotated` 返回 generation。
- 抓取策略插件（companion PR #1，@mjq2020）及“抓取策略插件”一节中的接口约定修复。
- 残差策略（见上文）。
- WebSocket 读取改用 `poll()`，不再用 `select()`（文件描述符 ≥ 1024 时 `select()` 失败）。
- Python < 3.11 时 `onnxruntime` 限制在 1.24 以下（1.24.3 没有 3.10 的 wheel）。
- 模块拆分（仅移动代码）：`onnx_policy`、`rmlp_export`、`policy_runner`。

## 相机画面方向：详细说明

- 「设置 › 相机画面方向」把相机画面设为 0° 或 180°（相机倒装时）。armd 写入 `/userdata/local/camera.conf`（与 reCamera 控制台同一个文件），只重启 rebot-vision，机械臂保持使能。控制台的 rebot-teleop 设置里有同一项（相机分组，画面旋转）。
- **相机标定只在采集时的画面方向下有效。** armd 随标定记录该方向（`calibration.json` 的 `orientation`，与标定在同一步写入；恢复备份时带回备份自己的记录）。
- **在控制台转动画面会先移除相机标定。** 已存另一方向的相机标定时，`POST /api/v1/vision/orientation` 返回 `409 CALIBRATION_WOULD_BE_RETIRED`（`MOTION_BUSY` 等忙碌拒绝在它之前返回）。控制台先发送转动请求；只有 armd 返回 `409 CALIBRATION_WOULD_BE_RETIRED` 时，才请用户确认，执行 WS 命令 `/api/v1/calibration/retire`（需要机械臂控制权和操作员会话），再次发送转动请求。移除成功后控制台立即显示备份名称，之后转动被拒绝或结果不确定时也会显示。以下任一项存在即视为已存相机标定：手眼标定、armd 写入的 rebot-vision 内参、标定得到的主点、与配置不同的抓取点或相机倾角（包括未做手眼标定时在画面中设定的值），或抓取任务覆盖项中的这些值。移除的内容：手眼标定、指尖、悬停验收和用标定板测得的桌面高度；标定写入抓取配置的值（主点、抓取点、相机倾角、焦距、桌面高度）恢复为配置预设值；抓取任务覆盖项中的画面坐标值（抓取点、主点、相机倾角）被删除；rebot-vision 的主点和畸变复位（其焦距保留）；运动学修正、关节零点和 MIT 鉴定保留。回复给出备份名（`backup_id`）。移除成功后若转动被拒绝（例如 `VISION_BUSY`），标定保持移除、画面未转动：可恢复回复中给出的备份，或再次转动。若设置已写入但持久性未知（`CAMERA_CONFIG_DURABILITY_UNKNOWN`），标定已移除，rebot-vision 按新设置重启；重启仍可能失败（`state: failed`）。`GET /api/v1/vision/orientation` 报告 `state: ready` 且 `applied` 为新方向时，新画面才算确认；保留标定的转动（转回记录的方向）也是如此。移除标定和恢复备份需要可用的相机画面：画面只镜像或只翻转、或 rebot-vision 未恢复时，它们返回 `CAMERA_ORIENTATION_UNSUPPORTED` / `VISION_UNAVAILABLE`；把画面转到记录的方向（或 0° / 180°）即可。画面只镜像或只翻转、且已存相机标定的方向未知时，控制台无法恢复（每次转动都要先移除标定，而移除标定需要可用的画面）：请在 reCamera 控制台（rebot-teleop 设置，相机分组，画面旋转）把画面设为 0° 或 180°，再用「移除相机标定并重新标定」。备份名在移除标定的回复中。转回已存标定的方向时保留标定。
- 用户确认移除标定后，WebSocket 命令 `/api/v1/calibration/retire` 必须发送 `{"confirm":true}`。确认字段缺失、类型错误或为 `false` 时，服务返回 `400 INVALID_COMMAND`，不会创建备份或更改标定。
- 恢复备份：`GET /api/v1/calibration` 列出备份；WS 命令 `/api/v1/calibration/restore`、参数 `{"backup": "<名称>"}`（需要机械臂控制权和操作员会话）恢复其中一个，连同它的方向记录。移除标定时的临时目录不会出现在备份列表中，也不能恢复。
- 在别处（reCamera 控制台）转动画面后，抓取、测量和相机坐标系移动会以 `CALIBRATION_ORIENTATION_MISMATCH` 拒绝，直到重新标定或把画面转回。采集和悬停检查在转动后的画面中可用，但若方向不一致来自标定写入的内参记录，rebot-vision 仍保存旧标定的方向时不报告 ArUco 标记位姿：请从「移除相机标定并重新标定」开始（见下文）。
- 没有相机标定时两种方向都使用配置预设值；相机正装而画面为 180° 时，预设几何不正确（请在实际使用的方向下标定相机）。在画面中选取的抓取点（控制台选取工具）以及其他画面坐标的抓取设置（主点、相机倾角，包括抓取任务覆盖项）不是预设值：开启本功能时，写入它们要在请求体根部给出选取时的帧（`generation`：检测帧的 `{instance_id, frame_seq}`，或相机快照的 `{instance_id, camera_epoch, kind: "snapshot"}`），armd 随之记录画面方向（没有标定记录时写入 `grasp_setup.json` 的 `image_orientation`）；它们只在该方向下有效，计为已存相机标定，移除标定时复位。请求自身 `overrides` 中的这些值属于该请求及其图像框的 `generation`。标定应用、以及保留现有抓取任务的恢复（另一工具的备份），会删除方向与新标定不同或方向未知的抓取任务画面坐标覆盖项；这种恢复还会把备份的相机无法在画面中定位的抓取点复位到画面中心，备份不含相机标定时把画面坐标的抓取设置恢复为配置预设。无法整体加载的 `grasp_setup.json` 保留可用的字段并记录被丢弃的字段（不再整体退回配置预设）。1.6.7 无法读取带 `image_orientation` 的 `grasp_setup.json`（降级前删除该键）。下文的迁移会在抓取设置含画面坐标值的每台设备上写入该键（第一次启动时为 0°），没有标定记录时的画面坐标抓取设置写入也会写入（未开启本功能时同样如此），未开启本功能时保留画面坐标任务覆盖项的标定应用、以及保留备份相机无法定位的抓取点的另一工具备份恢复同样会写入：降级前请检查每台已标定的设备。
- 本版本之前保存的数据（相机标定、抓取设置中的画面坐标值、任务覆盖项）没有方向记录。开启本功能后第一次启动时迁移一次：画面为 0° 时 armd 写入记录 0（`calibration.json` 的 `orientation`、`grasp_setup.json` 的 `image_orientation`）；画面为 180° 时方向保持未知，只能用「移除相机标定并重新标定」解除拒绝（之后把画面转到 0° 也不再迁移：标记文件已写入）。随后 armd 在 `calibration.json` 旁写入标记文件 `camera-orientation-migrated`；此后没有记录的画面坐标数据在任何方向下都按未知处理。无法读取 `camera.conf`、有未完成的标定/零点提交（隔离启动），或写入记录或标记文件失败时，armd 不写标记文件，下次启动时再迁移；在此之前没有记录的画面坐标数据同样按未知处理。本版本之前生成的备份没有记录：迁移之后恢复，其相机标定在任何方向下都按未知处理（请重新标定）。只部分加载的 `grasp_setup.json` 不会被迁移改写（标定文件仍会迁移）；没有手眼标定时，其中的画面坐标值随后保持未知，需用「移除相机标定并重新标定」。在升级前于 180° 标定、又转回 0° 的设备必须重新标定（armd 无法判断）。armd 无法读取的记录，以及未开启本功能时写入的画面坐标值，同样按未知处理（桌面高度等与画面无关的值仍可用）。
- 开启本功能时，任何方向下的标定应用都必须列出其样本（`capture {orientation, generations}`），否则拒绝（`CALIBRATION_CAPTURE_STALE`）。只有所有视图都来自当前相机启动时，存储的标定会话才记录画面方向；来自更早相机启动的样本，只有当同一样本（实例和帧）存在于同一方向下存储的会话中时才接受。本版本之前存储的会话没有记录，不能应用：请重新采集。再次保存会话（向导自动保存）时，armd 此前已记录的样本保留其记录。指尖图像是没有帧号的相机快照：指尖样本给出 armd 在快照上标记的实例和相机代次（`X-Camera-Instance-Id`、`X-Camera-Epoch`），只在该相机代次内有效。实时检测流（`/api/v1/detection/ws`）的每帧带 `instance_id` 和 `frame_seq`。
- 已存内参的方向与画面不一致时，不报告 ArUco 标记位姿（仍报告标记角点）。没有方向记录的内参：预设或已移除的内参（主点在画面中心、无畸变）在 0° 和 180° 都报告位姿；本版本之前写入的标定内参（无记录、已标定的值）只在 0° 报告位姿。
- 在别处转动画面（方向不一致）后，请用「移除相机标定并重新标定」重新标定：它先移除旧标定；若方向不一致来自标定写入的 rebot-vision 内参记录，向导因此重新得到标记位姿（只由抓取设置造成的不一致、内参为预设值时，位姿一直可用）。移除标定只在抓取设置中的桌面高度仍等于标定保存的值（`calibration.json` 的 `table_z_m`）时复位它，只在焦距仍等于保存的内参时复位焦距；之后用 TCP 接触设定的桌面高度保持不变，无论是否做过手眼标定。只有开启本功能后第一次启动时画面为 0°（迁移把它们记为 0°），在 0° 重新标定才保留记录出现之前写入的抓取任务覆盖项；第一次启动时为 180° 则它们按未知处理，标定应用会删除它们。开启本功能时，标定应用以及保留现有抓取任务的恢复（另一工具的备份）的回复列出被删除的任务覆盖项（`dropped_task_overrides`，没有时为空列表）；同一工具的恢复放回备份中的任务，没有该字段；移除标定删除所有画面坐标覆盖项，不列出；未开启本功能时没有该字段。恢复不含相机标定的另一工具备份时，画面坐标的抓取设置全部回到配置预设（抓取点、无主点、预设倾角、无画面坐标任务覆盖项）。能访问 rebot-vision 控制端口的客户端仍可直接写入方向记录（该端口在本版本之前就存在）。
- SDK 和 MCP：开启本功能时，带图像框（`box_norm`、`target.box_norm`）的抓取、抓取试算或测量必须在请求体根部发送来源检测的 `generation: {instance_id, frame_seq}`（多视角测量的 `target.box_norm` 也是如此，不放在 `target` 里）；没有时 armd 返回 `409 CAMERA_GENERATION_REQUIRED`。不带框的请求不需要。标定悬停检查（`/api/v1/action/calib_hover`，新建和恢复的任务）需要其点位所依据的标定板图像的 `generation`。
- 未开启本功能（未设置 `ARMD_CAMERA_ORIENTATION`；安装包为 armd 和 rebot-vision 设置）时：标定应用把方向记为未知（`calibration.json` 的 `orientation: 1`，`GET /api/v1/calibration`、标定应用的回复和备份清单中也有；1.6.7 没有该键），不预览、不向 rebot-vision 发送方向记录，也不校验 `capture`；rebot-vision 报告 ArUco 位姿时不做方向检查；新标定无法定位的抓取点保持不变，存储的会话不记录方向，图像框不需要 generation，`/api/v1/calibration/retire` 和方向相关路由返回 404，相机快照不带 `X-Camera-*` 头。armd 接受 `capture` 和 `generation` 字段（标定应用、悬停、抓取设置、图像框），但不要求；rebot-vision 的状态、结果和内参格式与本版本之前相同。只含运动学修正的 `calibration.json`（移除标定后留下）在本版本中无论是否开启本功能都有效；1.6.7 不加载它。画面坐标的抓取设置写入（抓取点、主点、相机倾角，包括任务覆盖项）在 `grasp_setup.json` 中保存 `image_orientation: 1`（未知），之后开启本功能启动时不会把该值当作 0°；`GET /api/v1/grasp/setup` 的回复不含 `image_orientation`。1.6.7 忽略 `calibration.json` 的 `orientation`，但不加载带 `image_orientation` 的 `grasp_setup.json`（记录该文件无效并使用配置预设）：降级前删除该键。保留现有抓取任务的恢复（另一工具的备份）在未开启本功能时也删除抓取任务覆盖项中的画面坐标值（1.6.7 保留它们；此时回复不含 `dropped_task_overrides`）；未开启本功能时的标定应用保留它们，若仍有此类覆盖项，则把抓取设置的方向记为未知（`grasp_setup.json` 的 `image_orientation: 1`；没有此类覆盖项时不写抓取设置的方向记录）。未开启本功能时，这种恢复保留备份的相机无法在画面中定位的抓取点（与 1.6.7 相同），并把抓取设置的方向记为未知。
- 只镜像或只翻转的画面（在别处设置）会拒绝相机几何计算（`CAMERA_ORIENTATION_UNSUPPORTED`）；控制台提供 0° 或 180°。
- rebot-vision 重启期间拒绝相机几何计算（`VISION_UNAVAILABLE`）；按旧相机规划的动作以 `CAMERA_GENERATION_CHANGED` 结束。
- 接口：`GET`/`POST /api/v1/vision/orientation`、`POST /api/v1/vision/orientation/restart`，观测字段 `camera_orientation`，观测和 schema 字段 `calibration_revision`（已提交标定的版本号；每次标定应用、恢复、移除标定和关节零点提交都会变化，未开启本功能时同样如此；schema 中的值对应其 `camera_mount`），能力 `camera_orientation`（版本 1）。安装包以 `ARMD_CAMERA_ORIENTATION=on` 启动 armd；未设置时这些路由返回 404。
- 尚未测量：rebot-vision 重启耗时（30 s 预算为占位值）。

## 已测试

### 最终构建

- **未在任何机械臂上测试。**

### B601-DM，预发布构建 `1.6.8~dev2.a2603e1f`（2026-12-17 安装），无运动

- 本周期内电机在 CAN 总线上没有应答（2026-12-16 与 2026-12-17：Damiao ID 1 至 7 无应答；12-17 没有任何节点 ACK）。没有运行任何运动、使能、抓取或力矩测试。
- 在电机未上电的设备上观察到：`armd` 启动；`GET /api/v1/auth/status` 返回 200；机械臂相关路由返回 `503 ARM_SILENT`。从 `1.6.5~dev5` 升级到 `1.6.8~dev1`（2026-12-16）和从 `dev1` 升级到 `dev2`（2026-12-17）时，旧 `armd` 处于 detached SAFE-HOLD，收到第二次停止信号才退出（见“已知问题”）。

### SO-ARM101

- 未测试。最终构建时该设备无法连接。

### 主机与仿真

- `996861b2`（操作员 PIN 开关与预张开力矩修复）的合并门禁：`cargo nextest` 4379 项全部通过；clippy、doc 测试和 cockpit node 测试通过。
- 发布 commit `5805fd45` 的门禁：clippy 通过；`cargo nextest` 4388 项全部通过（跳过 17 项）；doc 测试（29 项）、cockpit node 测试和源码限制通过。SDK `516144f`：`pytest` 1640 项通过，跳过 42 项；ruff check 与 format 通过。
- 相机画面方向（最终集成 `9536bf1b`）：`cargo nextest` 4301 项全部通过；Playwright 驾驶舱流程针对主机上的 `armd` 与模拟的 `rebot-vision` 运行。
- Companion `516144f`：`pytest` 1640 通过，42 跳过（`--all-extras`）；ruff check 与 format 通过。

## 尚未在硬件上验证

- 本版本的全部改动，两台机械臂均未验证。
- PR #9 的 CAN TX 与清除故障改动，以及新的 `tx_frame_max_age_ms`，在上电的 B601-DM 上。
- 相机画面方向在设备上的表现，包括 `rebot-vision` 重启耗时。
- 残差策略在 SG2002 上的耗时与有人值守的运行。
- 单次抓取 `close_torque_nm` 在真实夹爪上。
- 工具 I/O 与吸盘抓取/放置在任何硬件上（本版本已禁用）。
- RobStride 与 FashionStar（沿用）。

## 已知问题

- 操作员 PIN 关闭（`security.operator_auth` = `off`）时驾驶舱没有任何标识；只有 K92 日志中的警告。
- CAN 总线无应答（电机未上电）时，升级软件包需要向旧 `armd` 发送第二次停止信号：它处于 detached SAFE-HOLD（`startup_energized`），收到第一次信号后继续等待。B601-DM 测试机的两次升级（2026-12-16、2026-12-17）都出现。
- 抓取策略：发布包中只有 `top_down` 和 `adaptive`；`ibvs_mask` 是仅用于仿真的构建 feature。只给点（`point_norm`，没有框）的抓取，在 `armd` 未声明 `ibvs_mask` 时由 SDK 拒绝。
- Damiao 清除故障：探测确认可能用到之后不属于该探测应答的 J1 反馈（没有探测最大时效）。
- 如果 `calibration.json` 里相机安装倾角超出 ±60°，`armd` 启动时会因内部故障退出，而不是忽略该文件。此问题在 1.6.8 周期内发现（至少从 2026-12-09 起存在），1.6.8 未修复。
- 工具 I/O 仍禁用（`disabled_in_release`）：已配置的工具适配器不会启动，工具命令被拒绝，不声明吸盘抓取与放置。
- 沿用 1.6.7：高 CPU 负载下 SO-ARM101 enable 可能失败（`FEETECH_GOAL_MISMATCH`，`ENABLE_FAILED`）；第一次 SAFE-HOLD release 可能以 `stale_feedback` 被拒绝；启动时丢应答可能锁存 `startup_energized` SAFE-HOLD。针对这些问题的修复分支未合入 1.6.8。1.6.7 说明中其他 SO-ARM101 条目本周期未复查。
- 相机画面方向：画面只镜像或只翻转、且已存标定方向未知时，需通过 reCamera 控制台处理（见详细说明）。`rebot-vision` 重启预算（30 s）为占位值。
- 降级到 1.6.7：1.6.7 不加载带 `image_orientation` 的 `grasp_setup.json`，也不加载只含运动学修正的 `calibration.json`（见详细说明）。
- 测试：部分墙钟相关的 RT 测试在主机整套测试负载下间歇失败（`BUDGET_EXPIRED`、零分配检查），单独运行通过。

## 不在本版本

- SO-ARM101 的高负载 enable、断扭矩与读调度修复（`fix/enable-under-load-v3`）。
- 工具 I/O 的完整启用（分发权限重新设计）。
- 贡献者 PR #8（@mjq2020）的其余部分：`ibvs_mask` 与整理桌面流程在硬件上的使用。
- 驾驶舱中的 PIN 关闭标识。
- `chunk_size` > 1、ONNX 残差模型或其他动作空间的残差策略。
- 扭矩 reducer 作为权威路径；1.6.7 SAFE-HOLD 改动的 Damiao 对应实现。

## 升级说明

- 新控制台设置 `security.operator_auth`（默认 `on`）；修改后需重启本应用才生效。
- 接口变化：观测字段 `camera_orientation` 与 `calibration_revision`；schema 字段 `calibration_revision`；能力 `camera_orientation`；策略观测与 `policy_stats` 中的 `residual_enabled`；`/api/v1/detection/ws` 每帧的 `instance_id` 与 `frame_seq`；相机快照的 `X-Camera-Instance-Id` 与 `X-Camera-Epoch` 头；`calibration.json` 的 `orientation`；抓取请求字段 `close_torque_nm`；profile 键 `tx_frame_max_age_ms`。忽略未知字段的客户端不受新增字段影响。
- 行为变化：带图像框的抓取、抓取试算和测量请求需要 `generation`（否则 `409 CAMERA_GENERATION_REQUIRED`）；SDK `516144f` 会发送，旧版 SDK 不会。标定应用需要 `capture`（否则 `CALIBRATION_CAPTURE_STALE`）；本版本之前存储的标定会话不能应用。在 180° 下保存过画面数据的设备，升级后需执行「移除相机标定并重新标定」。
- 降级到 1.6.7 之前，在每台已标定设备上从 `grasp_setup.json` 删除 `image_orientation`。
- 软件包不会在 `/userdata` 下安装任何内容，那里的设置不会被替换。修改画面方向时 `armd` 会写入 `/userdata/local/camera.conf`。`/usr/share/rebot-teleop/profile` 下的 profile 文件在升级时会被替换。
