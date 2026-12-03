# rebot-armd 1.6.3 发布说明

[English](release_notes_1.6.3.md)

面向 Seeed reCamera（SG2002）的 `rebot-armd`。继 1.6.2 之后。

1.6.3 对应 `v1.6.3` tag。除非某行写明“真机实测”或“SO-ARM101 实测”，下列结果均为主机或仿真结果。尚未完成的硬件检查列在“尚未在硬件上验证”。

下文标记：**[待验证]** 表示代码已在本版本中，硬件检查尚未完成。

## 发布文件

| 文件 | 说明 |
|---|---|
| `rebot-teleop_1.6.3_riscv64.deb` | reCamera 安装包（`armd`、`rebot-vision`、视觉模型）。用 `opkg install` 或在 reCamera 控制台安装。 |
| `armd-1.6.3-riscv64-musl` | 单独的 `armd` 二进制。 |
| `rebot-vision-1.6.3-riscv64` | 单独的视觉二进制。 |
| `SHA256SUMS` | 上述文件的校验和。 |

## 新增与变更

### 控制所有者：仅 executor

- legacy 控制所有者不再可选。所有获准的从手都运行在 RT executor 上：`rebot-dm`、`rebot-rs`、`sim` 和 `mock`，最多 8 轴。legacy 代码在 1.6.4 删除。
- `--owner` 接受 `auto` 或 `executor`。`--owner legacy` 和 `ARMD_RT_OWNER=legacy` 会在 armd 打开传输之前被拒绝，并给出修复方法。
- 已保存的 `arm.armd_owner = legacy` 按 executor 运行。armd 记录原文件和键，不改动已保存的文件，驾驶舱显示提示：“已保存的 legacy 设置已弃用，机械臂将使用实时执行器。请在控制台设置中改为 executor。”
- `K92rebot-teleop` 不再添加 `--owner`，通过 `ARMD_APP_CONFIG` 传递已保存的配置路径。
- `GET /api/v1/owner/status` 返回所有者、别名、启动状态和 SAFE-HOLD 状态。观测和诊断数据带有实际生效的所有者及其原因。
- 本版本在打开前拒绝的从手：FashionStar 和 Star ARM102（支持待定，见“支持的机械臂”），以及 SO-ARM100（未通过验证；`--feetech-qualification` 可准入用于测试）。
- 1.6.0 和 1.6.1 的文档描述过未认证从手以及 executor 启动失败时回退到 legacy。该回退已不存在。驾驶舱和文档中提到回退的文字已改写为原因、当前状态和适用的退出方式。

### 启动状态与 SAFE-HOLD

启动时 armd 在写线程上先对每个轴做一次探测，之后才恢复 `TIMEOUT` 并报告 Ready。探测结果分类如下：

| 启动状态 | 条件 | 结果 |
|---|---|---|
| Disarmed（已失能） | 所有轴均可归因为关闭，无故障 | 恢复 `TIMEOUT`，然后 Ready |
| Silent（`start_state = silent`） | 没有轴应答 | armd 停留在调试阶段，每秒重复探测，并以 `ARM_SILENT` 拒绝运动和使能。有轴应答后，启动在同一线程继续。紧接全静默探测之后的部分应答不做分类，1 秒后的下一次探测决定结果 |
| Faulted（有电机故障） | 没有轴使能，至少一个轴有具名故障，其余轴应答 | Ready 并带电机故障门禁：使能被拒绝并给出关节和故障名；由操作员清除故障。armd 不会自动清除 |
| Uncertain（不确定） | 所有应答为未知，且无矛盾 | 仅 RobStride 允许（见“支持的机械臂”）；使能仍需操作员操作并显示提示 |
| Energized / contradictory（带电或矛盾） | 任一轴使能、按稳定规则仍为部分应答、或证明失败 | 进入 SAFE-HOLD，原因为 `StartupEnergized` |

- 启动时已上力的 MIT 轴现在进入 SAFE-HOLD（1.6.2 的行为由 `tests/test_mit_startup.rs` 固定，该固定已翻转）。
- 在 SAFE-HOLD 中，由一个写线程保持其能证明已上力的轴。运动和重新使能被锁定。实时证据不再显示“已使能”的轴会被放弃，保持不受控，并作为未保持发布。
- 1.6.3 的退出方式：**在经验证的静止位释放**（操作员 PIN；每个轴的最新证据；关闭电机；电机连接关闭后 armd 退出；API 为仅限操作员的 `POST /api/v1/safety/safe_hold_release`）；停止 armd（任意姿态下电机都会关闭，请先支撑机械臂）；切断电源。在分离的 SAFE-HOLD 中，第一次关停信号继续保持，主动发出第二次信号才请求关闭力矩并退出。写线程无响应或无法确认保持时，请支撑机械臂并切断机械臂电源；没有实体急停时，切断电源也是退出方式。
- SAFE-HOLD 中的 Stop 不需要租约，任何已认证客户端都可以发送，因为它只会减少运动。E-stop 在保持周期应用之后按请求逐一应答；超时则回复 `ESTOP_UNCONFIRMED`，锁存保持不变。
- SAFE-HOLD 中的观测始终发布，并带有实际采样年龄和有效性标记；过期数据标为过期，不再以 503 代替。
- 写线程上运行挂死监控（50 ms）。检测到挂死时 armd 设置 `writer_hung` 和 `hold_unconfirmed`，锁存 E-stop 并隔离该写线程，不启动第二个写线程。阈值尚未在 SG2002 上实测 [待验证]。
- 写线程在打开传输之前创建。若启动在 armd 取得驱动后失败且无法确认失能，写线程在 SAFE-HOLD 中保留控制权。`--test-fail-executor-startup`（仅用于有人值守测试，仅限 `--follower rebot-dm`）会在任何设备锁定或打开之前注入线程创建失败。
- 从 SAFE-HOLD 回位后自动释放不在 1.6.3 中。

### 支持的机械臂

| 机械臂 | 1.6.3 中的状态 |
|---|---|
| B601-DM（Damiao） | executor。1.6.2 的真机验证于 2026-11-30 通过（见 1.6.2 发布说明）。1.6.3 于 2026-12-01 和 2026-12-02 在真机上运行过：使能与点动、电机未上电启动、夹爪标定、抓取、碰撞和 `TIMEOUT` 检查（见“验证”和“真机上发现的 B601-DM 修复，2026-12-02”）。 |
| SO-ARM101（Feetech STS3215） | executor，位置输出为 25 Hz，启动时以及每次 Enable 之前检查舵机设置；不带参数即在 executor 上启动（`owner_reason = auto_qualified`）。在一台 12 V 机臂上验证：S2、S3、S4 在 rc12 上通过（见“验证”）。详见下文。 |
| B601-RS（RobStride） | 以 `doc_based_unqualified` 准入 executor。 |
| FashionStar、Star ARM102 | 待定。在传输打开前被拒绝。FashionStar 适配器已存在，但尚无生产用的有界串口传输。 |
| `sim`、`mock` | executor。sim 协议为 v2，写线程交接不阻塞，带 sim RT 适配器。 |

#### SO-ARM101（Feetech STS3215）


- 输出频率为 **25 Hz**。executor 和 `so_arm101` 配置仍为 50 Hz；Feetech 适配器每隔一个调度周期服务一次，形成 40 ms 的总线机会。`describe` 中的 `control_hz` 保持 50。观测和驾驶舱遥测保持原有节奏，在两次有效回复之间重复位置。录制的示教和策略数据保持名义 50 Hz 元数据并可能重复样本，因此不代表每秒 50 次独立总线读数。
- 每条普通位置指令之前，同一周期内先做该关节的力矩检查（check-before-goal）。普通线上顺序为：六 ID `SYNC_READ 0x28/1`（力矩）、六 ID `SYNC_READ 0x38/2`（位置和状态）、然后一次 `SYNC_WRITE` 发送目标。
- 锁存按轴保存。收到可归因的力矩关闭报告或阻断性电机状态后，该关节停止位置输出，直到在驾驶舱或通过带租约的 WebSocket `torque` 指令显式执行 Enable。夹爪单独报告过载标志（`0x20`）不触发锁存；与其他异常位合并时才触发。力矩回复缺失或无效时，受影响关节暂停输出；连续 220 ms 没有有效证据时，当前运动结束，需重新发起。
- 恢复 Enable 的前置条件：没有轴在保持且整臂力矩关闭已确认、具备新鲜的已验证收纳位证据、实时电机状态无阻断位。随后执行一次整臂实测位置预置和验证。每个轴取得两次不同的新鲜上力样本后才清除锁存。清故障、正常回读、取消、超时和重连都不会清除锁存。拒绝响应为 `409 FEETECH_POSITION_INHIBITED`，`refusal_kind` 为 `disarm_and_rest_required`、`rest_required` 或 `blocking_live_status`。
- 在其他轴仍有响应时，某个轴连续两次干净静默后，被移出轮询成员。隔离运行在既有 `BUS_LOSS` 锁存之下。把该轴重新纳回轮询不会清除 `BUS_LOSS`；操作员需检查线缆和供电并清除故障。
- 在 STS3215 上，位置目标等同于隐式使能。SO-ARM101 实测：在 `TORQUE_ENABLE = 0` 时写入等于当前位置的 `GOAL_POSITION`，六个舵机全部上力，没有运动。因此 armd 不会向应保持失能的轴发送任何位置帧。
- 开启视觉时的 UART 约束（SO-ARM101 reCamera 实测）：sc16is7xx UART 的硬件接收 FIFO 为 64 字节，视觉负载下主机读取延迟时内核会记录 `ttySC0: Possible RX FIFO overrun: 64`。六 ID 长度 24 的读取（回显加回复共 194 字节）在 500 次中有 43 次无效，长度 8 的读取为 14 次；长度 1 和长度 2 的读取为 0 次。因此 armd 默认将每次交换的回显加回复限制在 56 字节以内，绝对上限 62 字节，更大的形式在发送前被拒绝，并且在期待回复的交换之前必须已完整读完上一次目标帧的回显。提高 UART 线程优先级没有改善：内核把请求限制为 FIFO 80，而视觉线程在 FIFO 90/95 上仍会抢占。
- 无视觉时的实测结果（SO-ARM101，力矩关闭，只读）：30 分钟内 17,855 次交换，无效或缺失 0 次；PING 首字节最大 1.368 ms，READ 最大 1.432 ms。
- 本版本接受的残余风险（引自 `docs/feetech_position_authority.zh-CN.md`）：“每条普通位置指令下发前均要求该关节先通过当次力矩开启检查（check-before-goal）。25 Hz 调度为从检查开始到舵机接受指令分配最多 **17.5 毫秒**（正常窗口通常不超过 **~18 毫秒**），前提是写入与总线时序满足实机验证边界。开启视觉负载时，主机写调用抢占尾延迟可使实测最差窗口达到 **~28 毫秒**，始终短于单个 **40 毫秒**控制周期。若在此窗口内发生无告警掉力，该位置指令可能使关节重新上力；若舵机未保留掉力迹象，该情况可能无法检测并反复发生。收到可归因的力矩关闭报告或阻断性电机状态后，该关节会被锁存并暂停接收位置指令，直到通过界面恢复入口显式执行「使能」。夹爪单独报告过载（`0x20`）时不触发锁存；合并其他异常位时仍会锁存。若当次回复丢失并被同格式旧回复顶替，检查可能读到过期的力矩开启状态；实时准入依赖对延迟回复交付时间上界的实机验证。”
- 返回时间晚于周期关闭截止点的位置写入，按物理接受未知计为超时，并发布在 `observation.rt_admission_metrics`（`overrun_count`、`admission_limit`、`max_observed_us`；未验证前 `admission_limit` 为 `null`）。
- **舵机设置检查。** 启动时以及每次 Enable 尝试中，armd 读取每个舵机的模式、角度限位、归零偏移、保护电流和过载力矩，以及当前位置，均为新读取（每次交换不超过 62 字节，线路静默 26 ms）。出现以下情况时，armd 拒绝 Enable，且不发送目标帧或力矩帧：
  - 某项设置与配置（`feetech.joints[]`）不一致：拒绝信息给出舵机、设置项、期望值和实测值；
  - 舵机的角度限位不是有效范围（最小值大于最大值，或最大值大于 4095）：拒绝信息给出该边界；
  - 某关节位于其舵机角度限位之外（`FEETECH_POSITION_OUTSIDE_LIMITS`，附关节、原始位置、最小值和最大值）。SO-ARM101 实测：不包含收纳位的限位使舵机把目标限制到范围内，Enable 时 J2 和 J6 发生了运动。

  所有拒绝均可恢复（机械臂保持 Idle），驾驶舱以中英文显示相关关节和修复方法。当所有舵机报告力矩关闭，但任一舵机的实测速度超过 0.05 rad/s 时，该次启动被判定为自相矛盾，armd 进入 SAFE-HOLD。
- 配置：`so_arm101` 和 `so_arm100` 的夹爪过载力矩为 25（LeRobot 写入的值；原为 40）。
- 套件：`kits/recamera-soarm101/` 记录了 reCamera + SO-ARM101 的硬件、舵机限位标定和封装（中英文）。
- 新增观测字段：`observation.position_inhibits`、`observation.isolated_axes`、`observation.rt_admission_metrics`，以及 `safe_hold.inhibited_axis_mask`、`isolated_axis_mask`、`holding_unconfirmed`。为空时均省略。线协议形状见 `docs/feetech_position_authority.zh-CN.md`。

#### B601-RS（RobStride）

- RobStride 适配器依据厂商协议文档编写，未在硬件上测试。协议资料中没有带回复归因的力矩状态字段，因此该适配器的力矩证据始终为未知。
- 因此该适配器以 `doc_based_unqualified` 准入：所有证据为未知且无矛盾时允许正常启动；使能仍由操作员执行；在已验证收纳位发出的力矩关闭请求会发送，并报告为未确认；收纳位门禁、故障处理和关停规则不变。驾驶舱和启动日志显示“未在硬件上测试；无法确认力矩状态”。该提示在所有启动状态下都会显示。

#### FashionStar 与 Star ARM102

- 两者在 1.6.3 中于启动时被拒绝，并给出原因和修复方法；在 1.6.2 上保持其 1.6.2 的行为。FashionStar 适配器及其“先输出后查询”调度器（总线上同时只有一个未完成查询，每个有待输出的轴一个时隙）已在代码库中；生产串口 I/O 尚未提供。

### 驾驶舱电机设置恢复（B601-DM）

背景：2026-11-30 电机欠压使 Damiao 的 `TIMEOUT` 寄存器在 J1–J6 上归零、J7 `CTRL_MODE` 变为 2，而 reCamera 保持在线。此后使能一直失败，直到重启 armd。

- `MOTOR_TIMEOUT_UNSET` 和 J7 模式失败现在会在驾驶舱打开一个恢复横幅，带 **恢复电机设置** 操作。该操作要求机械臂处于折叠收纳位且力矩关闭、反馈新鲜、持有控制租约，并且（armd 强制时）已解锁操作员 PIN。它通过既有的 `/api/v1/calibration/mit_timeout` WebSocket 事务，把配置中的 `TIMEOUT` 计数（B601-DM 为 2000，仅写 RAM，不写 EEPROM）写入 J1–J6，逐关节读回验证，不使能、不清故障、不改变力矩。六个关节读回通过后，横幅显示明确的 **使能** 步骤。写入部分成功或结果不确定时返回 `502 MIT_TIMEOUT_FAILED` 及逐轴结果。
- 不在收纳位的机械臂会得到现场恢复抽屉（力矩确认关闭时手动放到收纳位；否则依次支撑、断电、折叠、上电）。
- J7 `CTRL_MODE` 由下一次显式 Enable 恢复，而不是由“恢复”操作恢复。已验证过的 J7 如果漂移到模式 2，Enable 会以 `409 ENABLE_FAILED` 失败，并带 `details.ctrl_mode_readback_mismatch {joint: 7, expected: 4, observed: 2}`；清除故障后，下一次 Enable 恢复为模式 4。冷启动时 J7 处于模式 2 属正常情况，不会锁存故障。
- 线协议新增（均为可选）：`ArmObservation.motor_settings`（状态、恢复门禁、力矩与收纳位证据、最多 7 行 `joint, register, expected, observed, status, sampled_at_ms`；旧版服务端省略）；commissioning 回复上的 `restore_watermark {retired_uptime_ms, epoch_id, driver_generation}`；每个 `MOTOR_TIMEOUT_UNSET` 上的 `details.recovery_action: "restore_motor_settings"` 和兼容用的 `repair` 字符串；`ENABLE_FAILED` 上的 `details.ctrl_mode_readback_mismatch`。`MOTOR_TIMEOUT_UNSET` 的 `message` 中已移除英文操作流程。
- 适用范围：具有六个同值正数 `expected_timeout_counts` 且带 Damiao J7 位置力控夹爪的 Damiao 配置。J7 的 `TIMEOUT` 和 J1–J6 的 `CTRL_MODE` 不在扫描和恢复范围内。
- 无需 Enable 即可发现寄存器复位的空闲扫描在本版本中未启用（见已知问题）。横幅由 Enable 被拒绝触发。
- 在复现 `TIMEOUT = 0` 后对真机做恢复检查：尚未完成 [待验证]。

### 真机上发现的启动、使能与标定修复（B601-DM）

2026-12-01 补充。

- **reCamera 上的启动。** 发布构建的一个编译器问题（LLVM RISC-V machine outliner）使 1.6.3 候选版本在 B601-DM 上启动即崩溃。现已针对 reCamera 目标关闭 outliner，二进制小 0.1 MB。armd 现在也可在没有网络命名空间的内核（reCamera 镜像）上启动。
- **armd 之后才给电机上电。** Enable 在发送任何指令之前重新检查电机范围和 `TIMEOUT`。电机没有应答时，以 `MOTOR_NO_REPLY` 拒绝，列出关节，并提示“检查电机供电，然后再次点击 Enable”。机械臂保持 Idle，不锁存故障。此前这种情况会锁存一个不可恢复的 `ENABLE_FAILED`，Clear fault 无法清除。
- **启动时的 `TIMEOUT` 恢复。** 每轮状态窗口为 20 ms（原为 8 ms）。真机上 8 ms 时恢复在两个关节之后中断。错误信息现在列出缺少状态的电机。
- **夹爪空行程标定。** 行程速度按至少 400 ms 窗口内的夹爪进度判断。在 B601-DM 上，逐样本检查会对空载夹爪（粘滑）报告 `CALIBRATION_OBSTRUCTED`。修复后实测：14/14 次行程用时 177 s，基线已学习。
- **空闲时验证并恢复。** 机械臂空闲、力矩关闭且遥测为最新时，驾驶舱提供 **验证并恢复**。此前该按钮需要一个恢复门禁，而空闲反馈（每个 tick 只轮询一个关节）从未满足它。armd 在写入之前先收集收纳位证据；停止、忙碌、力矩开启、不在收纳位和遥测过期仍会阻止该操作，验证失败时显示 armd 的拒绝信息（中英文）。
- **不一致记录在 E-stop 复位后保留。** 实测的 `TIMEOUT` 不一致保留在 `motor_settings` 中，直到该关节更新的回读将其替换；E-stop 复位不再清除这些行。
- **重复的力矩关闭请求。** 对力矩已关闭的机械臂（力矩意图为 Off、有因果性的失能证据、此后无 Enable）执行 Disable 时，直接确认，不发送任何帧。修复前在真机上实测：即使在收纳位也以 `ARM_NOT_AT_RESTING_POSE` 被拒绝，原因是空闲反馈已有 100–180 ms 的延迟。真正的力矩关闭仍要通过收纳位门禁。
- **对遗留的电机错误执行 Clear fault。** 空闲时，armd 启动之前遗留的电机错误，在机械臂已失能且位于收纳位、且每个关节的状态都不超过 250 ms 时，可通过 Clear fault 清除。此前要求不超过 100 ms；空闲刷新每个 20 ms tick 只轮询一个关节，真机上所有关节从未同时满足（600 个样本中 0 个），Clear fault 因此被拒绝。拒绝信息会指出状态过旧的关节。
- **收纳位上丢失租约。** 机械臂在已验证的收纳位保持时丢失租约，力矩关闭（真机实测：2 s 内关闭）。在租约丢失之前开始的 Park 会完成夹爪闭合和停靠。
- **真机测试中发现的驾驶舱修复：** 夹爪数据流、预设结束和标定向导的稳定判定，改为按一个时间窗口内的位置判断，不再依据单个速度样本；手眼采集要求当前的关节反馈；故障横幅显示一句面向用户的话，armd 的原始文本放在“Technical details”下；夹爪面板操作与其他运动控件使用同一门禁；专家模式标签和手机端页头不再被截断；在回读行之后失败的恢复保持未确认状态。
- **CAN TX 停滞提示。** 当 armd 怀疑 CAN 发送端停滞（`observation.can.suspected_tx_stall`，`describe` 中的 `hardware.can_diagnostics`）时，驾驶舱显示原因和恢复步骤（中英文）。

### 在真机上发现的 SO-ARM101 与 Feetech 修复（2026-12-02）

在两台 SO-ARM101（reCamera，开启视觉）上验证 1.6.3 候选版本 rc2 至 rc12 时发现。

- **开启视觉时的 Enable。** rc2 开启视觉时，Enable 3 次中有 3 次被拒绝，提示某个随机关节“readback unverified”：回复窗口为 3 ms，而首个回复字节在请求后最长 13.6 ms 才到达。Enable 现在让读取保持开放以接收延迟的回复。SO-ARM101（12 V 机臂，开启视觉）在 rc3 上实测：Enable 首次即成功。
- **目标位置回读保护与运动监控。** Enable 现在通过回读证明目标位置和当前位置，并在 Enable 后的 500 ms 内监视未被指令的运动。目标位置回读不一致，或该窗口内出现未被指令的运动，会触发保护性力矩关闭（作为第三个明确的力矩关闭例外，用户 2026-12-02 决定）。背景：2026-12-02（rc2，视觉关闭，1 号机臂）Enable 后 1 s 内 J4 由指令 0.101 rad 被驱动到实测 -1.971 rad（Overload `0x20`、FollowingError）。**根因尚未找到。** 只读诊断未在源码中发现关节互换，该事件也未在 12 V 机臂上复现（目标位置回读等于当前位置）。保护机制限制影响范围；它能否捕获原始事件未验证。
- **保持挂起的力矩关闭。** 在 Fault（BusLoss）下，WebSocket `torque(false)` 曾以 `is_torqued = false` 被确认，而六个舵机仍有力矩，原因是 Feetech 通道返回 `Done(Unconfirmed)`，监督层将其当作成功。现在关闭请求保持挂起，每 200 ms 重试一次（包括 BusLoss 期间），直到每个轴都被确认关闭。Broker 和 legacy 的 WebSocket 力矩关闭以 `FEEDBACK_UNCONFIRMED` 结束，不再返回成功。Park 的完成判定和其他驱动不变（见“已知问题”）。
- **写入闭合预算。** 回显的定时写入（力矩关闭探测）的闭合预算为 6（原为 3）。经静止位验证的定时关机现在发送保护性关闭。
- **温度合理性。** 一个校验正确的 150 °C 字节曾在真实温度 33 °C 时使 J3 触发 `ThermalTrip`，并且由于随后的关闭未被确认，机械臂在 Fault 中保持力矩约 45 分钟（SO-ARM101 S4 长时运行，rc4）。每个轴现在拒绝 0..100 °C 以外的值和 1 s 内超过 10 °C 的跳变，并发布 1 s 内最近三个有效样本的最小值。5 s 内没有有效样本时温度为 NaN，力矩开启期间会锁存 `INVALID_TELEMETRY`。
- **持续的保护性关闭。** 保护性关闭在 8 x 25 ms 的连发后仍未被证明时，锁存 `DisableUnconfirmed`，每 200 ms 重试，与租约、后续温度样本和 BusLoss 无关，直到驱动确认每个轴都已关闭。用户请求的（非保护性）关闭保持有限次数的重试。
- **启动重新探测。** 力矩关闭启动时有一个舵机没有有效回复（开启视觉时的 UART 丢字节）会进入 SAFE-HOLD。探测现在会探测其余舵机，并在所有应答舵机都证明力矩关闭时重新探测（最多 3 次，间隔 1 s）。显示力矩开启的回复仍立即进入 SAFE-HOLD；重新探测后仍缺失的回复保持矛盾状态。Park 后手腕下垂、速度寄存器非零的情形以同样方式重新探测（仅当位置同时变化超过 2 步才算运动）。远离收纳位的力矩关闭启动会发布 `owner_status.startup_warning`，启动本身不变。
- **Park、重新 Enable 后的关机。** Park、再次 Enable、再停止 armd 之后，经静止位验证的关机一直挂起（rc11：静止判据挂起，没有关闭写入；rc10 上 3 次停止全部被拒绝）。带载的 STS3215 在保持目标附近读数有 ±1 步波动，重复的保持目标除非位置恰好等于目标，否则被计为运动。重复的保持目标在读数与上一个已证明的目标相差不超过 3 步时，现在不算运动。静止判据仍在每次读取时检查位置容差和速度。被拒绝的定时关机会记录一条决策记录。
- **SO-ARM101 配置。** 收纳位为 `[0, -1.94, 1.66, 0.12, 0, 0]`（原为 `[0, -1.65, 1.55, 0.5, 0, 0]`），J2 下限 -2.10 rad，J3 上限 1.80 rad。两台 LeRobot 归零的机臂折叠收纳位于 J2 -1.905 和 -1.971 rad、J3 1.671 和 1.646 rad，位于机械限位上；带载时 J3 停在 1.684 rad。原限位（J2 >= -1.745，J3 <= 1.69）把该位姿排除在外：启动锁存 `SERVO_NO_BRAKE`，从收纳位出发的第一次运动被 `SOFT_LIMIT_EXCEEDED` 拒绝。收纳侧的限位现在位于机械限位之外。12 V 机臂还需要单台的保护电流（310，配置值为 500）。
- **简单模式点动。** `move_relative` 接受 `jog: true`（能力 `move_relative_jog`）：直线路径结束时动作即结束，没有最长 2 s 的稳定阶段（`|cmd - meas| < 0.05 rad`）。SO-ARM101 驾驶舱分段点动，稳定阶段使机械臂在每段之后停下（J3 下垂中位数 0.047 rad）。`jog` 在 `move_to`、`path: "joint"` 和同侧接近时被拒绝。驾驶舱平移摇杆每段发送 0.35 s 的摇杆行程（30 % 时 31.5 mm），姿态摇杆在本地保持 J4/J5 目标。仅有主机和 mock armd 测试；未在 SO-ARM101 上实测 [待验证]。

### 真机上发现的 B601-DM 修复（2026-12-02）

- **碰撞保护的收纳位豁免。** 折叠的 B601-DM 无论手腕姿态如何，J3 都靠在支撑上。腕部容差为 0.08 rad 时，J4 在 -0.141 rad 使豁免失效，受支撑的 J3 负载（7.8-8.7 N.m）在每次 Enable 时锁存 `COLLISION`。J1 和 J4-J6 现在的收纳位容差为 0.15 rad，支撑豁免容差为 0.5 rad；受支撑的 J2/J3 保持 0.08 rad。该保护默认关闭，阈值未标定。保护机制的重新设计计划在 1.6.4。
- **Damiao `TIMEOUT` 恢复。** 启动时恢复 `TIMEOUT`（已关闭电机的 RAM 寄存器）只需要每个电机的新鲜因果关闭证据、力矩关闭，以及常规的停止、E-stop 和截止时间门禁。此前整台机械臂必须位于收纳位范围内，腕部偏离收纳位 0.105 rad 就会阻止恢复和每一次 Enable，直到重启 armd。对 `TIMEOUT` 回读不符的已关闭电机，Enable 每次尝试写入一次配置值，仅当所有关节回读正确时才继续；否则以 `MOTOR_TIMEOUT_UNSET` 拒绝。真机实测（rc7）：启动时无需重启即恢复 `TIMEOUT`。
- **力矩关闭拒绝文案。** 因关节偏离收纳位而拒绝时，消息指出该关节的偏差和限值。

### 抓取修复（B601-DM，2026-12-02）

在真实 B601-DM 上对香蕉做点选抓取时发现。每项改动都有主机和仿真测试。

- **触发式检测保持相机。** 触发式抓取在跟踪期间保持相机（`rebot-vision` 相机保持），每个触发帧最多等待 2500 ms。丢失按帧计数（`lost_frames`），时间从稳定后开始计；此前 `lost_timeout_s` 从调用时开始计时，抓取在 2 帧、1.6 s 后以 `TARGET_LOST` 结束（设备上每个触发帧耗时 0.6-1.5 s）。
- **更换标签后的跟踪。** 在相机朝下位姿，检测器把同一根香蕉标为“vase”（0.29-0.33）或没有检测，抓取以 `TARGET_LOST` 结束。跟踪器仍优先匹配同标签目标；没有同标签目标时，在其他标签的检测与预测框 IoU 不小于 `match_iou`、或中心靠近预测且面积为预测的 0.5-2 倍、或框沿某一轴占满图像 0.9 时接受它。其他位置的其他标签干扰物仍为 `TARGET_LOST`。新增 `ActionStatus.label_flip {count, label}`（没有标签变化时不出现）。
- **被裁切框的宽度。** 在约 0.15 m 的相机朝下位姿（垂直视场约 25 度），香蕉框越过图像边界，抓取以 `NO_WIDTH_EVIDENCE` 失败。框接触边界的视图现在按其沿夹爪轴向的横截面计入（边界切断该横截面时拒绝；长物体端部被裁切则通过）。没有可投影的接近视图时，下降前的门禁只使用从扫描位姿看到的框；接触边界的扫描框不构成证据。`max_grasp_width`、夹爪余量和桌面高度门禁不变。新增 `ActionStatus.width_source`（`full_view`、`cross_section`、`scan_view`）。
- **端部被裁切的框的 J6 对齐。** 仅在两端被边界切断的长框沿用掩码或深度角度做 J6 对齐（此前为 `skipped:border`）。
- **到达极限处的向外倾斜。** 0.40 m 远的香蕉做垂直向下抓取需要 J2 -123 度（限位 -120 度）。垂直向下不可达时，抓取回退为工具向外倾斜 10-20 度（`max_tool_tilt_deg` 20）。真机实测（rc3b）：0.40 m 处的 dry-run 在倾斜后可达。带倾斜接近模式的抓取不在 1.6.3（1.6.4）。

### 热点（reCamera）

- reCamera 只有一个射频（wlan0 STA 和 wlan1 AP 共用 phy#0）。2026-12-02 在两台设备上实测：wlan0 关联在 2.4 GHz 信道 6，而热点运行在 5 GHz 信道 44，热点不可见；改到信道 6 后立即可见。`network.ap_band` 为 5g 且 `network.ap_channel` 为 0 或未设置（控制台默认值）时，热点在 wlan0 已关联期间使用 wlan0 的频段和信道，否则使用 5 GHz 信道 44（回退为 2.4 GHz 信道 6）。固定了频段或信道时保持不变，wlan0 在另一信道时记录警告。热点运行期间，守护每 5 s 检查 wlan0，仅重启 armd 自己的 hostapd 到新信道（最多每 30 s 一次）。
- 默认 SSID 为 `reCamera-Arm-Teleop-XXXX`（wlan1 MAC 的后 4 位十六进制，否则取 wlan0）。此前所有设备广播相同的 SSID。`network.ap_ssid` 为空或为旧默认值时使用新名称，其他值保持不变。实测：DM 机臂 `reCamera-Arm-Teleop-3FE3`，SO-ARM101 机臂 `reCamera-Arm-Teleop-F8C7`，均在信道 6。

### 驾驶舱

- 事件台账：驾驶舱用一个台账记录 Enable 和恢复的拒绝事件。每个拒绝事件在回复到达时指定唯一的归属（电机设置横幅、Feetech 锁存横幅、故障行或提示条）。重复的、过期的或来自已替换连接的终态不会重新打开事件，较新的 J7 拒绝会作废较旧的恢复回执。
- Feetech 锁存横幅与恢复 Enable，以及现场恢复面板。文案（中英文）见 `docs/feetech_position_authority.zh-CN.md`。
- 按机械臂自适应的界面：驾驶舱根据 `/api/v1/observation/schema` 生成一个机械臂描述（关节名、仅在配置声明时才有的夹爪、笛卡尔控制族、模型）。有效但未识别的配置只提供关节点动，并提示“仅关节控制。此配置未配置笛卡尔控制。”（英文原文：“Joint control only. This profile has no configured Cartesian controls.”）SO-ARM101 提供五个臂关节和一个旋转夹爪，通过 `move_relative` 做基坐标系 XYZ 步进。B601-RS 提供关节行，并显示“此配置没有可用的 3D 模型。”（英文原文：“3D model unavailable for this profile.”）B601-DM 和 SO-ARM101 的模型随 `.deb` 打包；模型缺失时移除图形并显示提示。可选的配置 `ui` 块声明这些选择。界面细节打磨在 1.6.4。
- SAFE-HOLD 横幅和“释放”控件提供中英文。

### API 与 WebSocket

修复 executor 与已文档化的 WebSocket API 之间的差异（自 1.6.0 executor 成为默认所有者起存在；1.6.2 已列为已知问题）：

- 运动 ACK 包含 `control_mode`、`is_torqued`、`safety_state` 和 `status`，取自已发布状态。
- Park 的 `expected_duration_s` 包含 0.8 s 的稳定余量。
- 直线和关节运动回传 `action.tag`；位姿运动回传 `action.approach` 和 `approach_signs`。
- 抓取 dry-run 先校验标签，再报告 `NOT_ARMED`。
- 序列的 `expected_duration_s` 包含最后的 1 s，运行截止时间随之调整。
- 回传 `action.phase_ms`。
- executor 无法归属、且不带 generation 的帧现在会收到 `lease_lost` 回复；此前没有回复。
- 未知的 command 或 action 返回 `400 INVALID_COMMAND`；executor 此前返回 `503 EXECUTOR_ROUTING_PENDING`。
- WebSocket 回放语料已用 executor 重新录制。除两处已批准的差异外，回放零差异。
- 行程标定、其 REST 路由（不支持的方法返回 404 和 405）以及租约与后台围栏在 executor 上运行。

### 其他修复

- **SO-ARM101 停止与重启。** 在空闲、力矩关闭的 SO-ARM101 上停止 armd，约一半的尝试被拒绝（"Shutdown refused: hardware disable is not confirmed"；SO-ARM101 实测：2 次停止中 1 次被拒绝，重复停止随后锁存 `DRIVER_WRITE_FAILED`）。关机检查要求每个舵机有两次力矩关闭读数，其中较旧的一次不超过 100 ms；空闲读取每 160 ms 重复一次，因此证明在每个周期内只有约 80 ms 有效。关机准入和提交现在等待有效证明（最晚分别到关机截止时间 600 ms 之前的 250 ms 和 50 ms），等待期间锁存停止，总线只有只读流量。证明规则不变。修复后在 SO-ARM101 上实测：10 次停止 10 次确认，每次 6–7 s（含服务脚本）。
- **关节静止且超出限位时的 `SERVO_NO_BRAKE`。** 消息现在为 "Joint '<name>' reads <q> rad, outside its profile limits [<min>, <max>] while the arm is still. Check the servo calibration (homing) or the profile limits, then restart armd."。此前为 "invalid or infeasible servo braking state"（SO-ARM101 启动时实测）。其他情形保持原文。驾驶舱恢复文案指出标定和配置方面的原因（中英文）。
- **识别运行时的深度图。** 开启连续分割时，`GET /api/depth` 排在最多两轮识别之后等待并超时（真机实测：3 次请求全部返回 504）。现在，待处理的深度请求在第一个可用帧上运行，仅连续模式的工作让后；触发式流水线（用于测量和抓取的 YOLO + 深度）不变，已在进行的推理不会被打断。真机开启识别时实测：6 次深度图全部在 1.4–2.1 s 内完成。驾驶舱等待 7.5 s，识别运行期间超时会给出相应说明（中英文）。
- WebSocket 运动在规划之后发现机械臂相对规划起点漂移（`StartDrifted`）时，基于新反馈重新规划。此前 executor 直接返回 `PLAN_STALE`，不重试。带禁入框并施加负载的主机测试：16 次运行中 0 次返回 `PLAN_STALE`；基线构建为 2 次。
- 工作空间证书中的可达范围和关节对可达范围边界计入标定的关节角增益（`1 + scale`）。此前，加载了 `scale` 非零的运动学修正时，证书可能按该比例低估单元扫掠的位移。改动只涉及可达系数（`joint_reach`、`joint_reach_for_frame`、`pair_relative_reach`）。
- 起点处或起点附近的自碰撞拒绝（起点位于建模间隙之内）现在提示：“The arm starts inside the modelled clearance of <pair>; armd cannot plan a move out. Support the arm, cut power or move it away from the base by hand, then restart.” 该提示出现在 HTTP、WebSocket 和 RT 写线程路径上。行为和错误码不变。
- Phase B 抓取停止矩阵的一个测试修改了断言：热故障之后使能帧发送数必须为 0；总线丢失之后必须没有运动，且只在最后实测位姿处保持。
- 驾驶舱：不带 `motor_settings` 的帧不再重置已知的驱动 generation（此前会清除已打开的拒绝事件）。
- 构建：`wasm32` 库构建曾因 `MAX_DOF` 位于特性开关之后而失败；现已移到不受开关限制的 `rt_core::ids`。`cargo check --target wasm32-unknown-unknown --lib --no-default-features` 在 `eaa84ff1` 上通过。

## 验证

主机和仿真结果，除非某行写明“真机实测”或“SO-ARM101 实测”。

- 完整 `cargo nextest`（`--features testing`），`arch/1.6.3` 在 `42202e22`（版本 1.6.3）：3591/3591；加入 SO-ARM101 准入改动（`06e6b96f`）：3592/3592；加入 `SERVO_NO_BRAKE` 消息修复：3592/3592。clippy 无告警。部分对时序敏感的测试在大量并行负载下失败过，单独运行时通过；它们记为不稳定测试，尚未关闭（`m13` 电源诊断、`sim_rt_contract::stop_hold_stalls…`、`pf1` WebSocket 回放、`diagnostics::tick_records_lock_wait…`）。
- 驾驶舱 JS 测试和 9 个 Playwright 套件在 `42202e22` 通过。`tests/test_cockpit_boot.js` 曾失败（`LEDGER is not defined`，测试框架过时）；已在发布前修复（见下文最终门禁）。
- 分配与锁套件 167/168、WebSocket 回放 8/8 零差异（重新录制的语料）、clippy、riscv64 与 wasm32 构建、feature-off 构建、源文件大小限制、Playwright 套件（三种模式、电机设置规格和 SO-ARM101 锁存规格）在任务板记录的合并点通过。
- `arch/1.6.3` 上的 Python MuJoCo 仿真套件：43/43。
- SO-ARM101 硬件，只读且无运动（力矩关闭，SO-ARM101 实测）：视觉关闭 600 s，21,762 次读取（每个舵机的力矩、位置、速度），缺失 0；视觉开启 600 s，21,402 次读取，缺失 0，无 RX FIFO 溢出。两次运行中六个舵机静止时的速度读数均为 0（运动阈值 0.05 rad/s = 33 counts/s）。
- 1.6.3 候选版本在 SO-ARM101 上不带参数启动（SO-ARM101 实测）：executor 所有者，`start_state = disarmed_confirmed`，力矩关闭。使用该候选版本的随附配置时，该台架机臂的折叠收纳位（J2 −1.916 rad）超出 J2 限位（±1.745 rad），启动锁存了 `SERVO_NO_BRAKE`；随附配置此后已修改（见“在真机上发现的 SO-ARM101 与 Feetech 修复”）。
- B601-DM，1.6.3 候选版本 rc1 和 rc2（真机实测）：设备端冒烟测试（重启后日志 0 个错误、`disarmed_confirmed`、J1–J6 的 `TIMEOUT` 为 2000、驾驶舱 Enable、E-stop、E-stop 复位、Park 和力矩关闭）；回滚到 1.6.1 发布包并重新安装：两者均以 Idle、力矩关闭、无故障启动，配置文件和操作员 PIN 文件不变。
- 1.6.3 候选版本的真机验证（B601-DM，办公室机臂，真机实测）：S2 使能与点动通过；S4 电机未上电启动通过（观测报告 `ARM_SILENT` 并附供电提示）；S6 在上述标定修复后通过。SG2002 上的 RT 释放时序：空闲 p99 4.67-4.76 ms，点动最大 12.95 ms，0 次跳过。
- 1.6.3 候选版本 rc12（`1.6.3~rc12.eaa84ff1`）在 SO-ARM101 上，12 V 机臂，开启视觉，不带 `--feetech-qualification` 参数（SO-ARM101 实测）：
  - S2（在收纳位 Enable、保持 30 s、在收纳位力矩关闭）：通过，保持漂移 0.0061 rad。
  - S3（J1-J5 往返、J6 开合）：J1-J6 通过。
  - S4（长时运行，70 min，开启视觉）：149 个循环（745 段，目标相对于固定的稳定长时运行向量），无拒绝，无故障，最高温度 37 °C，6 次 tick 超时（第 54 和 88 循环为 J3，第 127-129 循环为 J5/J1/J5），最大 tick 13.7 ms；结束时停靠，Idle，收纳位力矩关闭。rc12 上较早的一次运行在第 21 循环因地面 `WORKSPACE_VIOLATION`（夹爪胶囊 -0.9 mm）停止；诊断发现是测试脚本缺陷（每段目标为新测量值加增量，跟踪误差逐循环累积），按现有证据 armd 没有缺陷；各段现在相对于固定的长时运行向量。位置写超时的 `admission_limit` 未由本次运行得出 [未验证]。
  - Park、重新 Enable、停止 armd：3 次中 3 次在 5 s 内停止，所有力矩寄存器为 0。
  - rc10：10 次重启 10 次 Idle（启动重新探测在第 3-5 次触发）。
  - 此前在 rc4 和 rc5 上（12 V 机臂，开启视觉）：S2 和 S3 通过；两次 S4 提前停止（rc4：上文的 150 °C 样本触发 `ThermalTrip`；rc5：J3 末端误差 0.055 rad 超过 0.05 容差，随后出现地面拒绝），已修复或在上文说明。
- `rc/1.6.3-rc3` 上 rc12 的门禁（构建 `eaa84ff1`，夹具修复 `f78e35d6`）：
  - `cargo nextest`（`--features testing`，3679 个测试）：3677 通过，2 个失败。一个失败是夹具 `feetech_lost_torque_reply_is_resurveyed_and_starts_idle`，它仍使用旧收纳位（J4 0.5 rad）并触发偏离收纳位警告；在 `f78e35d6` 修复，之后 Feetech 验证套件 51/51 通过。另一个是 `joint_tracking::tracking_active_lead_transitions_with_leases_and_faulty_driver` 的栈溢出（SIGABRT），任务板未对其归类；本草稿未重跑 [未验证]。`f78e35d6` 之后未重跑完整套件 [未验证]。
  - 分配与锁套件 255/255（跳过 2 个）；WebSocket 回放 8/8；libtest `safety` 368/368，`api` 97 通过、1 个忽略（默认和 `--test-threads=1`）；clippy 无告警；riscv64 与 wasm32 检查通过；源文件大小限制通过（任务板）。
  - feature-off 测试构建（不带特性的 `cargo test --no-run`）失败（`test_enable_failed_ctrl_mode_detail` 中的 `E0599`）；在 rc10 和 `arch/1.6.3` `7bb69c0f` 上同样失败，不属于发布门禁。
- 发布提交 `d647b219` 上的最终门禁：`cargo nextest`（`--features testing`）3679/3679；分配与锁测试 255/255；WebSocket 回放 8/8；libtest `api` 97 通过、1 忽略（默认线程与 `--test-threads=1`）；libtest `safety` 在 `--test-threads=1` 下 368/368（默认线程下 1 个失败，`m13_rt_executor_diagnostics_power_reads_live_state_hub`，一个计时测试，在 1.6.3 之前的版本上也约 20 次失败 1 次）；clippy 无告警；riscv64 和 wasm32 检查；源文件行数限制；15 个驾驶舱 JS 测试与自检；10 个 Playwright 测试集。
- B601-DM，候选版本 rc3b 至 rc8 在真机上，2026-12-02：0.40 m 处香蕉的 dry-run 在倾斜后可达（rc3b）；启动时无需重启即恢复 `TIMEOUT`，热点在 STA 信道上可见（rc7）；真机抓取尝试 #1（获取阶段 J1 2.10 超过 2.00 N.m 阈值，`COLLISION` 误触发）和 #2（`TARGET_LOST`，"No detection frames arrived"）以及 rc7 驾驶舱抓取（`NO_WIDTH_EVIDENCE`）促成了上述修复。带这些修复的香蕉抓取尚未在真机上完成 [未验证]。
- 未测量：1.6.3 构建与 1.6.2 基线的 SG2002 tick 耗时对比（共享 RT 契约的冻结对比）、挂死监控阈值、Feetech 80 ms 空闲力矩轮询定时器（审查遗留项）。

## 尚未在硬件上验证

- B601-DM：复现复位后的 `TIMEOUT` 恢复、机械臂断电时的启动状态（预期 10 秒后 `start_state = silent`）、SAFE-HOLD 在收纳位的释放。
- SO-ARM101：第二台（非 12 V）机臂上的最终构建、位置写超时对应的准入上限（未验证期间 `admission_limit` 保持 `null`）、开启视觉的 30 分钟延迟测试、机械臂上的简单模式点动，以及抓取或其他接触类任务。S2 至 S4 仅在 12 V 机臂上于 rc12 通过。
- 真机上的 RobStride。

## 已知问题

- SO-ARM101 J4 失控：2026-12-02（rc2，视觉关闭，1 号机臂）Enable 后 1 s 内 J4 由指令 0.101 rad 被驱动到实测 -1.971 rad。根因未知。该事件未在 12 V 机臂上复现，1 号机臂上单独的预置也保持了 J4。目标位置回读保护和 500 ms 运动监控是缓解措施；它们能否捕获原始事件未验证。
- Feetech 的 Park 以 `Unconfirmed` 结束（某个轴从未给出两次力矩关闭读数）时，可能被报告为完成。此行为与之前的版本相同，修复计划在 1.6.4。此状态下客户端请求的力矩关闭以 `FEEDBACK_UNCONFIRMED` 结束，关闭请求保持挂起。
- 抓取：倾斜接近模式不在 1.6.3（1.6.4）。持物状态下 Park 会在收纳位松开物体。
- B601-DM：碰撞保护默认关闭，阈值未标定。2026-12-02 真机上出现两次误触发（J1 慢速摩擦爬升、J3 恒定支撑负载）。重新设计计划在 1.6.4。
- SO-ARM101 标定：随附的 `so_arm101` 配置假定 LeRobot 归零（中位姿态读数为 2048 counts）。其收纳位以及 J2、J3 限位现在覆盖两台 LeRobot 归零机臂的折叠收纳位（见“在真机上发现的 SO-ARM101 与 Feetech 修复”）。折叠收纳位超出配置关节限位时，启动会锁存 `SERVO_NO_BRAKE`；消息给出关节、其读数和限位。舵机角度限位不包含当前位置时，Enable 被拒绝。请按套件流程（`kits/recamera-soarm101/calibration/`）为舵机归零并安装单台配置。SO-ARM100 在启动时被拒绝（未通过验证）。
- 机械臂已处于建模间隙内的位姿时，自碰撞恢复会被拒绝。1.6.3 中的拒绝提示会说明手动恢复方法。规划层面的修复（D-RECOVER-A，以及用于 Home、Park 和向外点动的 ESCAPE 规则）在 1.6.4。
- 工作空间证书中近平行线段的距离回退（1.6.1 和 1.6.2 已存在）在真实距离为 0 时可能返回约 2.5e-7 m。该值远小于 52 mm 和 84 mm 的胶囊半径。1.6.3 未修复。
- 与上一次运动方向相反的禁入框逃离，在机械臂仍滞后于指令时被拒绝（真机：2.4 mm）。计划在 1.6.4。
- 在大工作空间中靠近禁入框扫描可能超出 20 ms 周期（见 1.6.2 发布说明）。
- 电机寄存器复位的空闲检测（`TIMEOUT` 扫描）已实现，但在 SG2002 验证前默认关闭。恢复由 Enable 被拒绝触发。目前没有空闲时的电机设置扫描：armd 运行期间发生的 `TIMEOUT` 复位会在下一次 Enable 时显现。
- 在单核 SG2002 上，tick 统计快照偶尔会被标记为 lapped。控制时序不受影响，仅涉及诊断数据。
- 若通用的总线丢失处理顺序不发送保持帧而力矩保持开启，Damiao 的 100 ms `TIMEOUT` 看门狗可能在非收纳位关闭电机。依据代码阅读得出，未在硬件上观察到。
- FashionStar：在经验证的静止位释放被拒绝（保持周期会重置其静止窗口）；生产串口传输尚未实现。
- 驾驶舱仍有部分错误消息使用 1.6.2 的措辞。完整的错误消息重写在 1.6.4。
- 共用的恢复横幅模块（电机设置与 Feetech 锁存目前使用各自的代码）在 1.6.4。
- 计划在 1.6.4：D-RECOVER（STRICT 严谨性与有限精度形式化、ESCAPE）、D-SWEEP、T1b（CAN TX 调度器与豁免类强制）、D-EVID、legacy 代码删除。

## 升级说明

- 线协议的改动均为增量：新增可选观测字段（`motor_settings`、`position_inhibits`、`isolated_axes`、`rt_admission_metrics`、`safe_hold` 掩码）、新增可选 `details` 字段、新增错误码（`ARM_SILENT`、`FEETECH_POSITION_INHIBITED`、`ESTOP_UNCONFIRMED`、`FEEDBACK_UNCONFIRMED`）、新增可选 `ActionStatus` 字段（`label_flip`、`width_source`）、`move_relative` 的 `jog` 标志（能力 `move_relative_jog`），以及新的仅限操作员的路由 `POST /api/v1/safety/safe_hold_release`。忽略未知字段的客户端无需修改。
- 行为变更：`legacy` 所有者设置按 executor 运行；`--owner legacy` 和 `ARMD_RT_OWNER=legacy` 在启动时失败；启动时有轴已上力的机械臂进入 SAFE-HOLD，需要释放、停止 armd 或切断电源；`MOTOR_TIMEOUT_UNSET` 的 `message` 不再包含英文操作流程（请使用 `details.repair` 或 `details.recovery_action`）；executor 的 ACK 和时长字段现在与文档化的 API 一致（曾适配旧值的客户端需要重新检查）。
- 配置：`so_arm101.json` 保持 50 Hz；其收纳位、J2 下限和 J3 上限已修改（见“在真机上发现的 SO-ARM101 与 Feetech 修复”）。Feetech 的 25 Hz 输出来自每隔一个调度周期服务一次。B601-DM 的收纳位容差在 J1 和 J4-J6 上为 0.15 rad。
- 热点：默认 SSID 现为 `reCamera-Arm-Teleop-XXXX`，未固定信道时热点跟随 wlan0 的信道。保存了旧 SSID 的客户端需要加入新的 SSID。
- 已保存的所有者设置不会被改写。在控制台设置中把 `arm.armd_owner` 改为 `executor` 可去掉该提示。
- 依赖 legacy 专有行为的脚本不再有可固定的 legacy 所有者。
