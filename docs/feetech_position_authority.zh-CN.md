# Feetech 实时位置授权、恢复与上报契约

[English](feetech_position_authority.md) | 中文

本文记录 Feetech STS3215 实时位置控制（T2 里程碑 B）的所有者上报契约、恢复门禁、双语界面文案与残余风险边界。在实机验证与独立审查通过前，生产环境的 Feetech 实时准入保持关闭。

## 1. 残余风险与验证边界

每条普通位置指令下发前均要求该关节先通过当次力矩开启检查（check-before-goal）。25 Hz 调度为从检查开始到舵机接受指令分配最多 **17.5 毫秒**（正常窗口通常不超过 **~18 毫秒**），前提是写入与总线时序满足实机验证边界。开启视觉负载时，主机写调用抢占尾延迟可使实测最差窗口达到 **~28 毫秒**，始终短于单个 **40 毫秒**控制周期。若在此窗口内发生无告警掉力，该位置指令可能使关节重新上力；若舵机未保留掉力迹象，该情况可能无法检测并反复发生。收到可归因的力矩关闭报告或阻断性电机状态后，该关节会被锁存并暂停接收位置指令，直到通过界面恢复入口显式执行「使能」。夹爪单独报告过载（`0x20`）时不触发锁存；合并其他异常位时仍会锁存。若当次回复丢失并被同格式旧回复顶替，检查可能读到过期的力矩开启状态；实时准入依赖对延迟回复交付时间上界的实机验证。

力矩回复缺失或无效时，受影响关节暂停接收位置指令；重新确认力矩开启后可恢复保持。连续 **220 毫秒**没有有效证据时，当前运动结束并需重新发起。

### 准入指标：位置写超时计数（M-1）

由于主机调度抢占下无法在软件层对 `write()` 返回时间设硬上限，17.5 毫秒是调度预算而非物理硬顶。凡返回时间超过周期关闭截止点的位置写入，均按物理接受未知记录为超时（同时触发总线隔离），并在 `observation.rt_admission_metrics` 中作为独立准入指标上报：

- `overrun_count`：返回时间超过关闭截止点的位置写累计次数。
- `admission_limit`：声明的准入上限（未完成实机验证前为 `null`）。
- `max_observed_us`：实测最大检查到接受 / 写返回耗时（微秒）。

## 2. 静默 ID 隔离与 `BUS_LOSS` 锁存交互（m-4）

持续的干净授权静默（在至少有一个同总线关节响应的前提下连续 K = 2 次完整观测无应答）会将该 ID 移出普通轮询成员，但不新增独立的位置抑制锁存。静默隔离运行在既有 **`BUS_LOSS`** 锁存之下：该轴反馈老化超过 `BUS_LOSS_TIMEOUT`（或反馈有效性失败）后，SAFE-HOLD 与安全管理器锁存 `BUS_LOSS` 并将保持标记为未确认，且绝不触发 `DisableProtective`。

只读全掩码探测重新纳回仅恢复总线成员列表，**不会**清除已锁存的 `BUS_LOSS` 故障；用户仍须检查线缆与供电，并通过既有清故障流程解除故障。所有者观测与 SAFE-HOLD 观测通过 `observation.isolated_axes`（及 `safe_hold.isolated_axis_mask`）上报无响应关节名、电机 ID、连续静默次数、样本年龄与 `bus_loss_latched`。

## 3. 恢复使能门禁与线协议契约

恢复复用既有带租约 WebSocket 力矩指令（`body: {"enable": true}`，携带 `request_id` 与 `epoch_id`）。REST `POST /api/v1/torque` 维持租约拒绝。后台启动、重入及内部回位重使能（`ParkRearm`）均无权清除锁存。

1. **失能前置条件**：只要任一关节仍在保持或整臂失能未确认，即在预置位、状态重置与 Verify 之前拒绝（`FEETECH_POSITION_INHIBITED`，`refusal_kind: "disarm_and_rest_required"`），其余关节继续正常保持，**零保持断档、零夹爪目标变动**。
2. **收纳位与实时状态前置条件**：整臂确认力矩关闭后，须具备新鲜已验证收纳位证据（`refusal_kind: "rest_required"`）且**实时**电机状态无阻断位（`refusal_kind: "blocking_live_status"`，与历史锁存位分开判断；返回阻断关节、电机 ID 与原始 `live_status_bits` 并提示现场恢复）。预置位发送前会在同一授权下再次复核。
3. **整臂预置位与确认**：前置条件满足后执行一次整臂实测位置预置位（含夹爪实测位置）并进入 Verify，期间所有锁存保持不变。仅当整笔事务获得所有者最终确认，且每个关节在最后一次影响性写入之后具备两次不同的新鲜可归因上力样本且无新增异常状态时，才清除锁存。清故障、正常回读、单独预置位、取消、超时或重连均不会清除锁存。

### 观测与拒绝线协议

- `observation.position_inhibits`（无锁存时省略）：`{ code: "FEETECH_POSITION_INHIBITED", entries: [{ joint, joint_name, motor_id, reason ("torque_off" | "adverse_status"), latched_status_bits, live_status_bits, last_attributable_torque, sample_age_ms, sample_source, triggering_release }], recovery_ready, blocking_live_status_mask }`。
- `observation.isolated_axes`（无静默隔离轴时省略）：`[{ joint, joint_name, motor_id, consecutive_clean_misses, last_sample_age_ms, bus_loss_latched }]`。
- `observation.rt_admission_metrics`（驱动未上报时省略）：`{ overrun_count, admission_limit, max_observed_us }`。
- `observation.safe_hold`：新增可选字段 `inhibited_axis_mask`、`isolated_axis_mask`、`holding_unconfirmed`（为零或假时省略）。
- 拒绝响应 `ApiError`（`409 Conflict`，`code: "FEETECH_POSITION_INHIBITED"`）：`details: { refusal_kind, on_site_recovery, recovery_action: "leased_ws_enable", joints, inhibits, blocking_live_joints, prerequisites: { disarmed_confirmed, at_verified_rest, live_status_clear } }`。

## 4. 控制台双语文案表（EN / 中文）

| 位置 | EN | 中文 |
| --- | --- | --- |
| 一级横幅标题（位置抑制） | Position commands paused for {joints} | {joints} 已暂停接收位置指令 |
| 一级横幅标题（静默隔离） | {joints} not responding | {joints} 无响应 |
| 静默隔离处置提示 | No response from {joints}. Check cable and power, then clear the fault. | {joints} 无响应。请检查线缆与供电，然后清除故障。 |
| 整臂保持未确认状态 | Cannot confirm that all joints are held. | 无法确认所有关节均已保持。 |
| 可恢复提示 | At rest with torque off, hold "Enable" to recover. | 在收纳位关闭力矩后，长按「使能」恢复。 |
| 实时状态仍阻断 | {joints} still reports a motor fault. Start on-site recovery. | {joints} 仍报告电机故障。请开始现场恢复。 |
| 持续操作入口 | Start on-site recovery | 开始现场恢复 |
| 详情说明 | Check-before-goal window is normally up to ~18 ms (17.5 ms scheduled allocation), measured worst ~28 ms with vision on, always shorter than one 40 ms control period. A silent drop during that window may be re-energized by that goal and can repeat undetectably. An attributable torque-off or blocking motor status latches the joint until explicit Enable from the UI. The gripper's overload flag alone does not pause output. A matching late reply can replace a lost current reply. | 发目标前先检查力矩状态，窗口通常在 ~18 毫秒以内（调度预算 17.5 毫秒），开启视觉时实测最差 ~28 毫秒，始终短于单个 40 毫秒控制周期。若在此期间无告警掉力，该位置指令可能使关节重新上力，且若舵机未保留迹象可能反复发生且无法检测。收到可归因的掉力或阻断电机状态后会锁存该关节，直到在界面显式执行「使能」恢复。夹爪单独报告过载时不会暂停输出。同格式旧回复可能顶替丢失的当次回复。 |
| 现场恢复前置警告 | Support the arm first. The motors stop producing torque when power is cut, and a raised arm can fall. | 先扶住机械臂。断电后电机不再出力，抬起的机械臂会下落。 |
