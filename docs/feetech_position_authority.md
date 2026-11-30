# Feetech RT Position Authority, Recovery, and Reporting Contract

English | [中文](feetech_position_authority.zh-CN.md)

This document records the owner reporting contract, recovery gate, bilingual operator copy, and residual risk boundary for Feetech STS3215 real-time position control (T2 milestone B). Production Feetech RT admission remains closed until hardware qualification and independent review pass.

## 1. Residual Risk and Qualification Bounds

Each ordinary position goal requires a fresh torque-on check for that joint (check-before-goal). The 25 Hz schedule allocates up to **17.5 ms** (normally up to **~18 ms**) from the start of the check to servo acceptance, subject to the qualified write and wire timing bounds. Under vision load, host write preemption tails extend the measured worst check-to-acceptance window to **~28 ms** (always shorter than one **40 ms** control period). A silent torque drop during that window may be re-energized by that goal; if the servo retains no indication, the drop can go undetected and can repeat. An attributable torque-off report or blocking motor status latches the joint until explicit Enable from the UI recovery action. The gripper's overload flag (`0x20`) alone does not inhibit it; combined adverse bits still latch. If a matching late reply replaces a lost current reply, the check can read stale torque-on data; RT admission depends on bounding delivery of late replies.

Missing or unusable torque replies pause output for affected joints. A fresh torque-on check can restore Hold. After **220 ms** without usable evidence, active motion ends and requires a new request.

### Admission Metric: Goal-Write Overruns (M-1)

Because `write()` return time cannot be hard-capped in software under host preemption, the 17.5 ms figure is a scheduled allocation rather than an absolute hardware cap. Any goal write returning past the release closure deadline is recorded as an overrun with unknown physical acceptance (triggering Line quarantine) and exported separately as an admission metric in `observation.rt_admission_metrics`:

- `overrun_count`: cumulative count of goal writes whose return exceeded the closure deadline.
- `admission_limit`: stated qualification limit (`null` while unqualified).
- `max_observed_us`: maximum observed check-to-acceptance / write-return duration in microseconds.

## 2. Silent-ID Isolation and `BUS_LOSS` Interaction (m-4)

Sustained clean authority silence (K = 2 consecutive clean misses with at least one responding peer) isolates that ID from ordinary membership without creating a separate position-inhibit latch. Isolation runs under the existing **`BUS_LOSS`** latch: once the silent axis ages past `BUS_LOSS_TIMEOUT` (or fails feedback validity), SAFE-HOLD and the safety manager latch `BUS_LOSS` and mark holding unconfirmed without issuing `DisableProtective`.

Read-only full-mask probe re-admission restores Line membership only; it does **not** clear the latched `BUS_LOSS` fault. The operator must still inspect the cable/power and clear the fault through the existing clear-fault flow. Owner and SAFE-HOLD observations expose isolated axes in `observation.isolated_axes` (and `safe_hold.isolated_axis_mask`), naming the non-responding joint, motor ID, consecutive miss count, sample age, and `bus_loss_latched`.

## 3. Recovery Enable Gate and Wire Contracts

Recovery uses the existing leased WebSocket torque command (`body: {"enable": true}` with request ID and epoch envelope). REST `POST /api/v1/torque` retains lease refusal. Background startup, re-entry, and internal park/rearm callers have no latch-clearing authority.

1. **Disarm prerequisite**: if any axis is holding or whole-arm disarm is unconfirmed, recovery is refused (`FEETECH_POSITION_INHIBITED`, `refusal_kind: "disarm_and_rest_required"`) before preseed, state reset, or Verify, with zero Hold gap and zero gripper goal change on remaining axes.
2. **Rest and live-status prerequisites**: at confirmed whole-arm torque Off, recovery requires fresh verified rest-pose evidence (`refusal_kind: "rest_required"`) and clear **live** motor status (`refusal_kind: "blocking_live_status"`, distinct from historical latched status bits; names each blocking joint, motor ID, and raw `live_status_bits`, offering on-site recovery). Prerequisites are revalidated at preseed egress.
3. **Whole-arm preseed and Verify**: once prerequisites hold, one whole-arm measured-position preseed (including the gripper at measured position) and Verify run while all inhibits remain active. Latches clear only at final owner confirmation after two distinct fresh attributable On samples per axis after the last affecting TX and zero intervening adverse status. Clear Fault, good readbacks, preseed alone, cancel, expiry, or reopen never clear latches.

### Observation Wire Shape

- `observation.position_inhibits` (omitted when none active): `{ code: "FEETECH_POSITION_INHIBITED", entries: [{ joint, joint_name, motor_id, reason ("torque_off" | "adverse_status"), latched_status_bits, live_status_bits, last_attributable_torque, sample_age_ms, sample_source, triggering_release }], recovery_ready, blocking_live_status_mask }`.
- `observation.isolated_axes` (omitted when none active): `[{ joint, joint_name, motor_id, consecutive_clean_misses, last_sample_age_ms, bus_loss_latched }]`.
- `observation.rt_admission_metrics` (omitted when unreported): `{ overrun_count, admission_limit, max_observed_us }`.
- `observation.safe_hold`: adds optional `inhibited_axis_mask`, `isolated_axis_mask`, and `holding_unconfirmed` (omitted when zero/false).
- Refusal `ApiError` (`409 Conflict`, `code: "FEETECH_POSITION_INHIBITED"`): `details: { refusal_kind, on_site_recovery, recovery_action: "leased_ws_enable", joints, inhibits, blocking_live_joints, prerequisites: { disarmed_confirmed, at_verified_rest, live_status_clear } }`.

## 4. Cockpit String Table (EN / 中文)

| Placement | EN | 中文 |
| --- | --- | --- |
| L1 title (inhibited) | Position commands paused for {joints} | {joints} 已暂停接收位置指令 |
| L1 title (isolated silent ID) | {joints} not responding | {joints} 无响应 |
| Isolated silent ID fix | No response from {joints}. Check cable and power, then clear the fault. | {joints} 无响应。请检查线缆与供电，然后清除故障。 |
| Status if full hold unconfirmed | Cannot confirm that all joints are held. | 无法确认所有关节均已保持。 |
| Recovery available | At rest with torque off, hold "Enable" to recover. | 在收纳位关闭力矩后，长按「使能」恢复。 |
| Blocking live status | {joints} still reports a motor fault. Start on-site recovery. | {joints} 仍报告电机故障。请开始现场恢复。 |
| Persistent action | Start on-site recovery | 开始现场恢复 |
| Details | Check-before-goal window is normally up to ~18 ms (17.5 ms scheduled allocation), measured worst ~28 ms with vision on, always shorter than one 40 ms control period. A silent drop during that window may be re-energized by that goal and can repeat undetectably. An attributable torque-off or blocking motor status latches the joint until explicit Enable from the UI. The gripper's overload flag alone does not pause output. A matching late reply can replace a lost current reply. | 发目标前先检查力矩状态，窗口通常在 ~18 毫秒以内（调度预算 17.5 毫秒），开启视觉时实测最差 ~28 毫秒，始终短于单个 40 毫秒控制周期。若在此期间无告警掉力，该位置指令可能使关节重新上力，且若舵机未保留迹象可能反复发生且无法检测。收到可归因的掉力或阻断电机状态后会锁存该关节，直到在界面显式执行「使能」恢复。夹爪单独报告过载时不会暂停输出。同格式旧回复可能顶替丢失的当次回复。 |
| On-site recovery warning | Support the arm first. The motors stop producing torque when power is cut, and a raised arm can fall. | 先扶住机械臂。断电后电机不再出力，抬起的机械臂会下落。 |
