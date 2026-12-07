# rebot-armd 1.6.4 发布说明

[English](release_notes_1.6.4.md)

面向 Seeed reCamera（SG2002）的 `rebot-armd`。继 1.6.3 之后。

1.6.4 对应 `v1.6.4` tag（发布提交 `de0d2b7f` 加本次发布说明更新）。驾驶舱 WASM 笛卡尔点动作为需手动启用的预览版发布：用 `?cart=wasm` 启用，默认驾驶舱点动不变。除非某行写明“真机实测”或“SO-ARM101 实测”，下列结果均为主机或仿真结果。尚未完成的硬件检查列在“尚未在硬件上验证”。

下文标记：**[待验证]** 表示代码已在本版本中，硬件检查尚未完成。

## 发布文件

| 文件 | 说明 |
|---|---|
| `rebot-teleop_1.6.4_riscv64.deb` | reCamera 安装包（`armd`、`rebot-vision`、视觉模型）。用 `opkg install` 或在 reCamera 控制台安装。 |
| `armd-1.6.4-riscv64-musl` | 单独的 `armd` 二进制。 |
| `rebot-vision-1.6.4-riscv64` | 单独的视觉二进制。 |
| `SHA256SUMS` | 上述文件的校验和。 |


## 新增与变更

### 驾驶舱 WASM 笛卡尔点动（需手动启用的预览版，B601-DM 与 SO-ARM101）

- 驾驶舱可在浏览器中用 armd 自带的运动学模块计算笛卡尔点动步长，并流式发送全自由度 servo 帧。用 `?cart=wasm` 打开驾驶舱即启用。不带该参数时沿用原有点动，行为不变。`?cart=legacy` 与 `?cart=wasm` 同时出现时，无论顺序，以 `?cart=legacy` 为准。由于已知问题中列出的平顺性与跟踪限制，1.6.4 中它保持需手动启用。
- 页面加载 `/assets/jog_wasm.js` 与 `/api/v1/kinematics/jog.wasm`，并从 `GET /api/v1/kinematics/model` 读取运动学模型（字段 `wasm_jog {available, reason}`）。每帧带 `model_rev`（16 位十六进制，模型内容哈希）与 `jog {armed, stop_generation, seq}`。
- 回退：armd 报告 WASM 点动不可用、模型请求失败、模块加载失败或陷入 trap 时，驾驶舱切回原有笛卡尔点动并显示原因，例如“armd 报告 WASM 点动不可用（{why}）。当前使用标准笛卡尔点动。”
- 操作员 PIN：armd 强制 PIN 且会话未解锁时，模型请求被拒绝，驾驶舱使用原有点动。操作员解锁后，页面无需刷新即加载 WASM 模型（解锁时重试一次）。接管只发生在两次手势之间：模型加载时仍被按住的控件不会驱动机械臂，需重新按下。锁定或会话过期后回到原有点动。
- 两类机械臂都可使用：B601-DM（服务周期 20 ms）与 SO-ARM101（Feetech 调度输出，服务周期 40 ms）。按键、屏幕按钮与摇杆走同一路径。速度随驾驶舱速度设置缩放。B601-DM 的模块上限为线速度 0.3 m/s、角速度 1 rad/s。
- 驾驶舱输入围栏：手势处于 Idle 时执行“释放全部输入”或“作废控制意图”，会清除已按住的输入并要求重新按下；按钮输入在 `lostpointercapture`、`blur` 与页面隐藏时结束；手势结束时重新采样夹爪目标；新的 armd 会话重置代数水位，无需刷新页面即可再次按键；`wj.e.stop_unconfirmed` 在 `jog_gen` 越过已结束手势后清除（该问题在真机 B601-DM 上发现：机械臂进入 Idle 后点动一直无法再次启动）。
- 按配置限速：配置键 `jog_speed_scale_max` 限制点动；上限 = min(默认值, 速度上限) × 缩放。配置缺省该键时，Feetech 机械臂默认取 0.3，即 SO-ARM101 为 0.09 m/s 与 0.3 rad/s（`14669d46`、`95ba50c5`、`e0139562`、`81ff9809`）。B601-DM 不变，仍为 0.3 m/s 与 1 rad/s。该默认值出现之前，缺少该键的用户配置使 SO-ARM101 不受限，手机上 60 % 速度的手势在 100 ms 窗口内达到 25 至 200 mm/s。
- 滞后降速平滑：关节指令位置减测量位置超过 0.12 rad 时点动降低参考速度，达到 0.18 rad 时停止。现在对滞后做低通，上升限速、下降立即，并在起手时补偿偏移（`b4f23ab6`、`77a8f569`、`d29d76c9`）。改动前 SO-ARM101 上降速在 29 帧中的 20 帧生效，缩放 0.27 至 0.99（走停式运动）；SO-ARM101 仿真中抖动消失（1 次方向翻转，缩放单调），B601-DM mock 不变。WASM 与原生步长一致性：1000 步，0 失败。
- 原有点动与 WASM 路径不会

### 页面与 WASM 资源

- 客户端接受时，驾驶舱页面、`jmuxer`、`jog_wasm.js` 与 `jog.wasm` 以预压缩 gzip 提供，每种编码各有 ETag（`aca42299`、`e243ad09`、`029bf783`）。四者未压缩共 2.73 MB，gzip 后约 0.84 MB（gzip 数字为改动前的估算；rc3 构建上驾驶舱页面以 `content-encoding: gzip` 提供，416,527 B）。`instantiateStreaming` 可用，取回的 WASM 哈希与未压缩文件一致。

### 腕部摇杆与 Roll 按钮

- 简易模式，SO-ARM101：显示右侧腕部摇杆（上下 = J4 腕部俯仰，左右 = J5 腕部滚转），与 B601-DM 相同。左摇杆上的 Pose 按钮与 Shift 腕部模式在所有机械臂上隐藏；键盘 Q/E 与方向键不变。
- 专家模式笛卡尔摇杆输入，两类机械臂：Pitch 摇杆改为二维腕部摇杆（俯仰与滚转），滚转现在可通过触摸操作。
- B601 的 Roll± 按钮改名为 **Swing L / Swing R**（J5 在基座坐标系下的摆动）。已补充中英文文案。
- 摇杆在 360 至 1280 px 宽度内不重叠（Playwright，两类机械臂的 mock）。
- SO-ARM101 使用 `?cart=wasm` 时，平移与腕部滚转走同一路 WASM 流。回退到原有路径时，`move_relative` 平移段运行期间滚转不流式发送，因为 armd 在轨迹运行时拒绝 servo 帧。

### 点动围栏与 WebSocket 契约（API 客户端）

下列变更只作用于带 `model_rev` 与 `jog` 的 `servo` 帧。不带这两个字段的帧行为与 1.6.3 一致（WebSocket 回放语料 8/8，零差异）。

- 带 `model_rev` 而无 `jog` 的帧被拒绝：`servo_reject {reason: "jog_required"}`。
- armd 为每台机械臂维护一个 `jog_gen`。`jog.armed == jog_gen` 时手势有效。以下情况 `jog_gen` 前进：点动帧被拒绝、积压上限、模型变更、非点动 servo 目标替换已保留的点动目标，以及租约、epoch、停止或所有者变化。已结束手势的帧返回 `JOG_ENDED`。`jog.seq` 在同一 `armed` 内必须递增，违反时返回 `INVALID_JOG` 并结束手势。
- `stop_generation` 与已生效值不同的帧返回 `STOPPED`。
- 对点动帧的回复带 `jog {armed, seq}` 标签；`seq` 可为 `null`。
- 带点动标签的帧在入口的处理顺序：解析标签、传输容量（`BACKLOG_FULL` 时中止）、因果性未来停止检查（带标签的 `STOPPED`，不中止）、帧字段校验，其余状态由 RT 决定。非 RT 中止在 `jog_cause.code` 中报告 `BACKLOG_FULL`、`INGRESS_REFUSED`、`SUBMIT_REFUSED` 之一，具体原因见带标签的回复。
- 新增观测字段（始终存在）：`stop_generation`（已生效）、`jog_gen`、`jog_cause {gen, code}`。`jog_echo {lease_generation, armed, driven_seq, positions}` 在首个带点动标签的提交完成之前省略。`positions` 为按机械臂关节顺序、单位弧度的有效自由度切片，在全掩码提交完成时发布；任何 `jog_gen` 前进以及力矩或所有权边界都会清除它。
- 已确认的断力矩（Park、disable、租约看门狗 Park、过温、故障）使 `jog_gen` 前进一次，`jog_cause.code = TORQUE_OFF`；上升沿（使能）不前进。此前在真机 B601-DM 上，租约看门狗 Park 后机械臂进入 Idle 且断力矩，`jog_gen` 不变，下一次手势需要手动 Stop。
- `GET /api/v1/kinematics/model` 带 `wasm_jog {available, reason}`。
- 点动快照按实时服务周期构建，因此使用 `so_arm101` 配置的 mock follower（40 ms）上 SO-ARM101 WASM 点动自检通过。

### 抓取后端：按抓取任务选择规划器

- `GraspTask` 增加可选字段 `planner`：`top_down`（默认）或 `adaptive`。指定任务的抓取使用该任务的规划器。
- 抓取请求上的 `strategy`（`legacy` | `adaptive`）保留为别名。只给 `strategy`：使用它。只给任务 `planner`：使用它。两者都给且不同：`INVALID_COMMAND`，消息指出两者。都不给：`top_down`。驾驶舱仅在未选择任务时发送 `strategy`。
- 能力 `grasp_backends: [{name, available, reason}]`；能力版本 11 升至 12。任务规划器机械臂无法提供时（例如 5 自由度上的 `adaptive`，或 `grasp_select_exec` 关闭），返回 `TASK_UNSUPPORTED`，消息给出任务、规划器与处理办法。保存带未知规划器 id 的任务会被拒绝。
- dry-run：实机执行与 dry-run 共用同一个有序预检。dry-run 预测由已存任务、设置、机械臂运动学、工作空间与限位、目标几何以及调用时刻 `GET /api/mode` 与 `models.catalogue` 所报告的提供端能力决定的拒绝；不预测调用之后的提供端离线、模型切换时的 `VISION_BUSY`，或 `models.catalogue` 未声明的模型属性。带任务时回复 `task_supported`、`task_reason` 与 `needs_model_switch`，且不切换模型。不带任务的请求保持 1.6.3 的 dry-run 行为，不探测提供端。已存任务的 `models` 卸载了其 `requires` 所需槽位时，该任务列入 `GET /api/v1/grasp/setup` 的 `invalid_tasks`，使用时返回 `TASK_UNSUPPORTED`；其余设置照常加载。（`docs/agent_action_api.md`）
- 驾驶舱在所选已存任务无效时保持选中、显示原因并禁用 Go，不会回退到默认抓取。
- 本步骤未改动运动或执行器代码：两种规划器都生成现有的 `PlannedGrasp`，经现有编排器执行。
- 学习型模型抓取后端的契约（提供端侧推理、带版本的响应、有界候选、armd 自行推导并校验路径）已定义，留待后续版本；1.6.4 未实现也未随版本发布。
- 降级：含 `planner` 的 `grasp_setup.json` 会被 1.6.3 拒绝（`deny_unknown_fields`）。回退前先删除该字段。

### SDK（`rebot-companion`，独立分支 `feat/sdk-grasp-evidence`）

- `Arm.grasp` 转发检测的证据字段（轮廓、角度、宽度），任务选择的 adaptive 抓取可基于完整证据规划。
- `grasp`、`grasp_dry_run`、`grasp_any` 的文档与 MCP 工具描述写明规划器；`grasp_any` 遇 `TASK_UNSUPPORTED` 不再继续遍历。
- `AGENTS.md` 速查表：抓取行、`grasp_backends` 能力、`TASK_UNSUPPORTED` 行；dry-run 契约已记录。
- 轮廓单位依据声明字段或框判定，归一化坐标限制在 [0, 1]；轮廓顶点数有上限。
- 超过 1500 行的文件未增长（辅助代码移入新模块）。
- `uv run pytest -q`：`b175cd3` 时 1210 通过。提交 `0f372e0` 接受 WebSocket 关闭码 1012 至 1014 并报告关闭原因（此前 SDK 把 1013 当作无效关闭码拒绝）。该分支尚未合入 `rebot-companion` main。

### 其他

- 测试：`safety` 测试二进制中的 `m13` 电源诊断用例不再依赖固定时序（`7253f4cd`：mock 时钟在使能期间不再跑在前面，固定 sleep 改为带 10 s 期限的诊断轮询）。`-j 8` 下 safety 二进制：修复前 7/10，修复后 30/30。
- 测试：`dual_owner_mit_recovery` 在 8 MiB 线程栈上运行（变大的 `ArmObservation` 曾使默认测试栈溢出一次）。
- 门禁脚本（`gates-1.6.4.sh`）包含工具自检（`source_paths_test.sh`、CAN 停滞自检）。
- armd 在以 1013 关闭 WebSocket 之前记录一条带写线程致命原因的 WARN（`10ad9a93`）。

## 验证

除非某行写明“真机实测”或“SO-ARM101 实测”，均为主机与仿真结果。

- 合并分支 `feat/wasm-jog` 在 `c0e95ee0`（WASM 点动、腕部摇杆、断力矩沿、抓取后端、版本 1.6.4）：完整 `cargo nextest`（`--features testing`）3824/3824；分配与锁套件 260/260；WebSocket 回放 8/8；clippy、riscv64 与 wasm32 检查、点动 WASM 构建、源码大小限制、`source_paths`、CAN 停滞自检与 11 个驾驶舱 node 测试通过。发布 commit `v1.6.4` 上的最终门禁：待填。
- 发布提交 `de0d2b7f`（`8b8f1c23` 的代码合入 `main` 的热点 IP 文档与 CI 测试隔离）：完整 `cargo nextest` 3837/3837，分配与锁套件 260/260，WebSocket 回放 8/8，clippy `-D warnings`、riscv64 与 wasm32 检查、点动 WASM 构建、源码行数限制、`source_paths`、CAN 停滞自检与 12 个驾驶舱 node 测试通过。
- 发布候选：`1.6.4~rc2.10ad9a93` 门禁：`cargo nextest` 3826/3826，分配与锁套件 260，回放 8，clippy、riscv64、wasm32、点动 WASM、限制、`source_paths`、CAN 停滞与 11 个驾驶舱 node 测试通过。`1.6.4~rc4.9e9fee3c`（deb `2c139da8`）：`cargo nextest` 3836/3836，分配与锁 260，回放 8，工具与驾驶舱测试通过。其间 `test_drv_f1_lifecycle`（`safe_hold_and_handback_emit_and_flush_torque_shadow`）在负载下失败过一次，单独运行 3/3 通过。发布 commit `v1.6.4` 上的门禁：待填。
- SO-ARM101 mock follower 上的 WASM 点动
- 抓取后端 `feat/grasp-backends`：第 1 步（`5c1085f9`）完整 `cargo nextest` 3688/3688，最后一轮修复（`e865bc2e`）3697 通过、0 失败；回放 8/8，clippy，riscv64 与 wasm32 检查；新增套件 `tests/test_grasp_backends` 在两种所有者（legacy 与 executor）下运行，含表驱动的 dry-run/实机拒绝一致性测试。SDK `pytest` 1210 通过。
- B601-DM，真机，构建 `1.6.4~wj1.170f3be5`（办公室机组；浏览器脚本在办公室 Pi 上经局域网运行，HTTP RTT p50 20 ms、最大 32.5 ms），第 3 次运行，`?cart=wasm`，速度 10 %，每段按住约 0.3 s，起点为 inspect 位姿（J2 -1.167、J3 -1.565、J4 1.435 rad）：
  - WASM 点动持有数据流（`model_rev` `ec52d6c90ea930c7`，服务周期 20 ms，观测 49.2–50.2 Hz）。
  - 8 段的 TCP 位移与 TCP 峰值速度：z 上 3.0 mm / 12.6 mm/s，z 下 3.5 / 13.9，x 前 5.4 / 20.2，x 后 3.1 / 11.5，roll + 1.7 / 9.6，roll - 1.5 / 9.9，pitch - 1.7 / 14.4，pitch + 1.3 / 21.0。松开后继续位移 0.7–5.3 mm（B601-DM 位置速度滞后使运动大部分发生在松开之后）。
  - z 段有 1.3–2.4 mm 的 x 耦合。首帧到首个 echo 41–88 ms。服务节拍 p50 约 20 ms。
  - 1 次 `STOPPED` 拒绝，发生在松开之后；按住期间 0 次拒绝；页面错误 0；碰撞保护从未触发；无故障。
  - 回到起点：最大关节偏差 0.0088 rad。预设回零用时 10.3 s。最终状态：Idle、断力矩、无租约。
  - 第 1、2 次运行不计：第 1 次因脚本稳定超时中止；第 2 次脚本在动作开始前就判定“已稳定”，随后点动无法再次启动（即上文修复的 `wj.e.stop_unconfirmed`）。经 WAN 隧道（RTT 约 2 s）运行时，租约看门狗使机械臂 Park。
- SO-ARM101，真机，构建 `1.6.4~wj1`，第 2 次运行，`?cart=wasm`，速度 10 %，从折叠收纳位 `[-0.003, -1.962, 1.644, 0.133, -1.694, 0.020]` 起（浏览器脚本在办公室 Pi 上经 reRouter 运行，HTTP RTT p50 17.2 ms、最大 38.7 ms；关节偏差中止阈值 0.25 rad）：
  - WASM 点动持有数据流（`model_rev` `c4daa6c9cc844ff6`，服务周期 40 ms，Feetech 调度输出）。
  - 各段（TCP 位移 / 峰值速度）：z 上 5.4 mm / 27.1 mm/s，z 下 6.7 / 37.4，x 前 6.0 / 37.7，x 后 6.7 / 32.6，roll + 0.1 / 0.7，roll - 0.1 / 0.6，pitch - 2.6 / 12.3，pitch + 1.5 / 12.2。松开后继续位移 0.1–6.6 mm。
  - 方向：z 上一段使 TCP **下降** 5.1 mm，z 下一段使其上升 6.2 mm（x 后使 z 上升 4.7 mm）。见已知问题。roll 两段绕工具轴转 0.9 与 -0.6 度（指令 0.03 rad = 1.7 度）。
  - 首个 echo 55–96 ms。1 次 `STOPPED` 拒绝，发生在松开之后；按住期间 0 次；页面错误 0。回位偏差 0.023 rad。最终状态：Idle、断力矩、无租约。
  - 第 1 次运行（同一配置）：x 前一段使 J2 移动 0.153 rad，超过该次 0.15 rad 的中止阈值，脚本停止并保持。
- SO-ARM101 mock 与真机对比，同一起始位姿：mock 上首段 z 上使 TCP 上升 8 mm，无受限帧；真机不跟随小步长（见已知问题）。
- B601-DM，真机，构建 `1.6.4~rc1.de05e659`（SDK 脚本运行在 reCamera 本机 `127.0.0.1`）：香蕉俯视抓取，检测分数 0.93，dry-run 可达，`holding = True`，58 s；操作员取走香蕉，随后机械臂张开夹爪、回零并 Park（Idle、断力矩、无故障）。第 1 次（SDK 在 PC 上经 reCamera USB 链路）失败，第 2 次以 `TARGET_LOST` 结束（见已知问题），第 3 次成功。`grasp_backends` 报告 `top_down` 与 `adaptive` 均可用。
- SO-ARM101 关节步长跟踪，真机（`so-steps-20261203T024349Z`，在折叠收纳位与 inspect 位姿经点动发送 ±0.03 rad 步长）：稳态误差最大 0.046 rad（inspect 位姿 J3，-0.03 rad 步长）；见已知问题。

- B601-DM，真机，`1.6.4~rc2.10ad9a93`（A9，办公室机组）：
  - WASM 8 段通过；同样 8 段用原有点动运行作对比。WASM 停止距离在 8/8 段内不超过原有点动的 1.1 倍，x 前约为其一半（3.0 mm 对 5.7 mm）。
  - Keep-out：+X 按住在 TCP x 258.2 mm 处停止（箱面在 274.4 mm，夹爪几何先碰到），停止后位移 0.4 mm；撤回移动 11.9 mm，临时箱已恢复。
  - 地面用例未运行：见已知问题。关节限位用例未在硬件上运行：从 inspect 位姿起每个关节限位都需要大幅度运动。WASM 客户端在配置限位处停止（客户端限位停止，armd 不拒绝）；仅在 mock 上验证。
  - 为关节限位用例做的 J5 大角度预移动以 `BUS_LOSS` 结束（见已知问题）。
- B601-DM，真机，`1.6.4~rc1` 与 `1.6.4~rc2`（SDK 在 reCamera 上）：任务规划器 `adaptive`（任务 `t164_adaptive`）抓取香蕉 2/2 成功（检测 0.56；dry-run 可达；`holding = True`，约 58 s；第二次带 `pose_preferences` `vertical_weight 0`、`approach_side lateral`）。两次所选路径都是俯视：夹爪垂直下压。未出现斜向路径。从折叠收纳视角（香蕉 0.71）做 adaptive dry-run 用了 2000 ms 预算中的 77 ms，结果不可行：俯视路径遇到 `IK_BRANCH_FLIP`（J2 跳变 0.104 rad），斜向候选未通过几何门槛（夹爪轴倾斜 104、开口 44、深度带 26、夹垫重叠 26 个被拒）。抓取必须从观测位姿开始。立箱斜向尝试未检测到该箱（已加载的分割模型只返回 `chair` 0.27）。
- SO-ARM101，真机，`1.6.4~rc2`（A9，Pi）：WASM 8 段在 10 % 通过（按住期间 0 次拒绝；z 上 8.3 mm、峰值 38 mm/s；x 前 7.7 mm、峰值 44 mm/s；首个 echo 57–88 ms；节拍 p50 18–22 ms；回位偏差 0.034 rad，高于脚本 0.03 rad 阈值，已记录）。Keep-out：在 TCP x 261.8 mm 处以 `WORKSPACE_VIOLATION` 拒绝，之后位移 0 mm；随后撤回失败（-X 被 `WORKSPACE_VIOLATION` 拒绝，“previous depth 0.000, new depth 0.5 mm”，再 `STOPPED`，0 mm）；箱已恢复。见已知问题。
- 手机：操作员在 rc3 与 rc4 上用安卓与 iPhone 设备操作 SO-ARM101 驾驶舱。未在真机手机上测量指标。模拟移动端的 A8（Pi 上 Chromium 加 CPU 降速）无效：主机太慢（帧间隔超过 200 ms 使手势以 `JOG_ENDED` 结束），因此不给出数字。操作员对 SO-ARM101 的观察：升降与旋转平顺；前后与左右不平顺；B601-DM 上 60 % 速度时 WASM 点动不如原有点动平顺。
- 未测量：1.6.4 构建相对 1.6.3 的 SG2002 tick 时间，视觉开启时点动帧入口在 SG2002 上的开销。

## 尚未在硬件上验证

- 发布构建 `v1.6.4` 上的驾驶舱 WASM 点动：上述 A9 运行使用 `1.6.4~rc2`；B601-DM 与 SO-ARM101 手机运行使用 rc3 与 rc4。`81ff9809` 的限速默认值、手机上解锁后加载，以及 B601-DM 上滞后降速的改动，在最后一次改动后未在硬件上重新测量。
- 经 Wi-Fi 热点或 WAN 链路使用 WASM 点动；真机手机上的指标。
- 地面拒绝（未运行：有接触风险）、真机上的关节限位停止、SO-ARM101 keep-out 撤回（失败，见已知问题）。
- 第二台 SO-ARM101（非 12 V）上的 WASM 点动；RobStride；点动时开启碰撞保护。
- 抓取后端：adaptive 规划器的斜向路径在硬件上从未被选中；只运行过俯视路径（`adaptive` 规划器下 2 次，`top_down` 下 1 次）。
- 触屏设备上的腕部摇杆（仅 Playwright mock）。
- 自 1.6.3 遗留：SAFE-HOLD 在收纳位 Release；断电启动时 `start_state = silent`（见已知问题）。

## 已知问题

- SO-ARM101 小步长跟踪：在折叠收纳位与 inspect 位姿，伺服都不跟随小的点动步长。SO-ARM101 实测，±0.03 rad 关节步长：稳态误差最大 0.046 rad（`so-steps-20261203T024349Z`；J3 为 0.024 至 0.046 rad），关节只有在误差超过约 0.02 至 0.03 rad 后才会移动。inspect 位姿的 J3 对 +0.03 rad 步长移动 0 %；收纳位 J3 对 +0.03 移动 5 %、对 -0.03 移动 24 %；inspect 位姿 J2 对 -0.03 移动 32 %；J4 与 J2 的正向步长移动 92 至 96 %。在折叠收纳位 J2 可能单独移动，TCP 因此朝指令相反方向移动（z 上使 TCP 下降 5–7 mm，俯仰 +2.5 度；见上述真机运行）。armd 的指令末端位置与 WASM 目标正确（指令末端 z +4 mm），mock 从同一位姿移动 +8 mm。该现象符合伺服死区与低刚度（配置 `p_coef` 32、`i` 0），不是点动软件的问题。1.6.4 不改动增益；`so_arm101` 配置为 `calibrated: false`。SO-ARM101 的小幅点动可能不移动 J3 或 J2，TCP 可能偏离轴向。增益与死区寄存器实验以及跟踪误差标志计划在 1.6.5 完成。
- SO-ARM101 在原有 `move_relative` 段运行期间滚转不流式发送（armd 在轨迹运行时拒绝 servo 帧）。使用 `?cart=wasm` 时滚转走 WASM 流。不计划把 servo 合并进 `move_relative`。
- WASM 点动需要局域网质量的链路。经慢链路（隧道 RTT 约 2 s）时租约看门狗会 Park 机械臂并结束手势。驾驶舱请与机械臂处于同一网络。
- B601-DM：由于 Damiao 电机的位置速度滞后，松开后的位移与短按的整个位移相当（上述运行中 0.7–5.3 mm）。B601-DM 从折叠收纳位起的 z 段受工作空间限制（第 1 次运行中 0 至 1.8 mm）；8 段运行从 inspect 位姿起。
- WASM 点动是需手动启用的预览版（`?cart=wasm`）；默认仍是原有点动。B601-DM 上操作员认为 60 % 速度时它不如原有点动平顺。可能原因是滞后降速（0.12 rad 起）与 B601-DM 位置速度滞后（J1 时间常数约 0.7 s）；原有 B601-DM 点动没有降速。尚未用 B601-DM 轨迹确认。
- 手机上的 SO-ARM101 WASM 点动：横向（左右、前后）运动仍不均匀。SO-ARM101 J1 有粘滑（实测 0.32 至 0.93 rad/s），指令 J1 速度因滞后降速在 0.37 至 0.74 rad/s 间波动（rc4，速度未受限）。限速默认值意在缓解此问题；未重新测量。
- 折叠收纳位附近 SO-ARM101 下降：5 自由度机械臂在笛卡尔点动中保持俯仰与滚转，J2 到达限位后保持恒定俯仰的直线下降不可行，WASM 客户端停止点动（客户端限位停止）；J3 不会接手。靠近折叠工作空间时 J2 与 J3 可能摆动 0.37 rad 而 TCP 几乎不动。
- 地面：armd 的点动地面为夹爪角点 z 0，而 B601-DM 标定的桌面在 `table_z_m` 0.0098 m（基座上方 9.8 mm）。向下点动可能在 `WORKSPACE_VIOLATION` 之前把夹爪压入桌面约 1 cm（mock 在 TCP z 约 18 mm 处拒绝）。真机未运行该拒绝用例。点动时请远离桌面。
- SO-ARM101 keep-out 撤回：真机上从 keep-out 箱撤回被拒绝（见验证）。B601-DM 上撤回成功（11.9 mm）。可能原因：伺服死区造成的指令与测量位置差进入拒绝基线；未证实。
- B601-DM 在 J5 大角度预移动（从 inspect 位姿，`speed_scale` 0.2，0.01 至 1.974 rad）期间 `BUS_LOSS`：7 个电机在 18 ms 内全部无应答（最后功率估计 0.97 A），can0 进入 ERROR-PASSIVE。操作员反映机械臂略有下沉，判断是（电源或 CAN）线缆松动。恢复供电后 armd 以 `disarmed_confirmed` 启动，`TIMEOUT` 寄存器已恢复，无故障；未报告损坏。
- 碰撞保护默认关闭，阈值未标定（与 1.6.3 相同）。
- 经 reCamera USB 链路从 PC 驱动 B601-DM 抓取：2026-12-03 下降过程中 reCamera USB gadget 重新枚举（reCamera `dwc2` 新设备，PC 端 `cdc_ncm usb0`），链路中断，armd 的 WebSocket 写线程 `WRITE_TIMEOUT` 并以 1013 关闭，心跳停止，租约看门狗使机械臂 Park（无故障，未抓到物体）。请在设备本机（SDK 连 `127.0.0.1`）驱动抓取，不要经 USB 链路。armd 现在在 1013 关闭前记录写线程致命原因（`10ad9a93`）。
- 真机 B601-DM 上出现过一次抓取以 `TARGET_LOST`（“No frame captured after the motion settled within 1.0 s”）结束，无 USB 重置；重试成功。1.0 s 窗口与视觉帧率的关系尚未核对。
- 断电启动的 armd `1.6.3~rc8` 进入 SAFE-HOLD（`start_state` 矛盾、`bus_loss` 已锁存），而不是文档所述的 `silent`。SAFE-HOLD Release 被 503 `bus_loss` 拒绝；退出方式是文档所述的第二次关闭信号。待在 1.6.3 与 1.6.4 正式版上复核。
- 保存了 `planner` 的抓取任务无法被 1.6.3 读取（见升级说明）。
- `adaptive` 规划器之外的斜向抓取方式与学习型模型后端不在本版本（见“不在本版本”）。

## 有人值守验收

2026-12-03，操作员在机械臂旁，使用发布候选 rc1 至 rc4 运行（非 `v1.6.4`）。

| 检查项 | 机械臂 | 结果 |
|---|---|---|
| 俯视抓取（SDK 在设备上） | B601-DM | 通过（香蕉，`holding = True`，58 s） |
| adaptive 规划器抓取 | B601-DM | 2/2 抓取成功；两次均走俯视路径；斜向路径未验证 |
| A9：WASM 8 段 | B601-DM、SO-ARM101 | 10 % 通过 |
| A9：停止距离与原有点动对比 | B601-DM | WASM 在 8/8 段内不超过原有点动的 1.1 倍 |
| A9：keep-out 拒绝与撤回 | B601-DM | 通过（撤回 11.9 mm） |
| A9：keep-out 拒绝与撤回 | SO-ARM101 | 拒绝通过，撤回失败 |
| A9：地面拒绝 | B601-DM | 未运行（见已知问题） |
| A9：关节限位停止 | B601-DM | 未在硬件上运行（仅 mock） |
| A9：纹波 | B601-DM、SO-ARM101 | 未运行 |
| A8：手机上的驾驶舱 | SO-ARM101 | 操作员在安卓与 iPhone 上使用；未测量指标 |
| `v1.6.4` 上完整重跑 WASM 点动 | B601-DM、SO-ARM101 | 未运行 |

## 不在本版本

移至 1.6.5：

- 删除 legacy 控制代码。
- 碰撞保护重设计第一阶段的设备验收（需要带仪表的夹具）。
- Park-pending 重设计（Feetech Park 以 `Unconfirmed` 结束时可能被报告为完成；该状态下客户端断力矩以 `FEEDBACK_UNCONFIRMED` 结束）。
- `simplify-s1` 合并。
- SG2002 RT 栈高水位测量。
- 斜向抓取路径的硬件验证、观测视角漏检物体时跨扫描位姿的多视角抓取搜索、adaptive 路径选择的日志，以及 `TARGET_LOST` 的 1.0 s 取帧窗口与视觉帧率的关系。
- 关节限位处的点动（位置优先于姿态，或停止并说明）、按平台重做滞后降速（按机械臂设阈值或依据 echo 延迟）、地面取自标定的 `table_z_m`，以及伺服滞后下 SO-ARM101 的 keep-out 撤回（被拒后点动从测量保持位重新取种，或基线取测量与指令中更深者）。
- Feetech staged-candidate 提交，以及自描述 `jog_echo` 之外对 SO-ARM101 步进器的改动。
- 学习型模型抓取后端（契约已定义，未实现）。
- SO-ARM101 伺服增益与死区实验、跟踪误差标志。
- 1.6.3 说明中列为计划 1.6.4 的项目：D-RECOVER（STRICT 可靠性、ESCAPE）、D-SWEEP、T1b（CAN 发送调度器与豁免类强制）、D-EVID、驾驶舱错误消息重写、共享恢复横幅模块、机械臂滞后于指令时被拒绝的 keep-out 脱离。

## 升级说明

- 线协议变更为增量：观测字段 `stop_generation`、`jog_gen`、`jog_cause`、可选 `jog_echo`；servo 回复码 `JOG_ENDED`、`INVALID_JOG`、`jog_required` 与 `jog` 回复标签；运动学模型响应中的 `wasm_jog`；能力 `grasp_backends`（能力版本 12）；`GraspTask.planner`；抓取 dry-run 回复中的 `needs_model_switch`；`GET /api/v1/grasp/setup` 中的 `invalid_tasks`（1.6.4 新增）。忽略未知字段的客户端不受影响。
- 行为变更：已确认的断力矩会结束点动手势（`TORQUE_OFF`）；抓取请求给出 `strategy` 且任务 `planner` 与之不同时返回 `INVALID_COMMAND`；任务要求无法满足时返回 `TASK_UNSUPPORTED`。
- WASM 点动是需手动启用的预览版，按页面加载用 `?cart=wasm` 启用；没有改变默认值的设置项。新增可选配置键 `jog_speed_scale_max`；缺省该键的 Feetech 配置取 0.3。设备上的用户配置（如 `/userdata/rebot-teleop/profile/so_arm101.json`）无需修改。
- 带 `planner` 的已存抓取任务回退到 1.6.3：1.6.3 会拒绝该文件（`deny_unknown_fields`）；请先从任务中删除 `planner`。
- SDK：`rebot-companion` 分支 `feat/sdk-grasp-evidence`（随本次发布快进合入 main）增加规划器文档、证据转发与 WebSocket 关闭码 1012 至 1014。不带任务的 `strategy` 抓取可与 armd 1.6.3 配合。
