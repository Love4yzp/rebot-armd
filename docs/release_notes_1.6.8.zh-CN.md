# rebot-teleop / rebot-armd 1.6.8 发布说明（草稿）

[English](release_notes_1.6.8.md)

草稿：只填写了相机画面方向一节。下列结果来自主机、mock 和仿真，本节内容未在设备上运行。c875ad98 的 armd 和 rebot-vision 设备目标交叉编译成功；这只是编译证据，不是设备测试。

## 新功能

### 相机画面方向 0° / 180°

- 「设置 › 相机画面方向」把相机画面设为 0° 或 180°（相机倒装时）。armd 写入 `/userdata/local/camera.conf`（与 reCamera 控制台同一个文件），只重启 rebot-vision，机械臂保持使能。控制台的 rebot-teleop 设置里有同一项（相机分组，画面旋转）。
- **相机标定只在采集时的画面方向下有效。** armd 随标定记录该方向（`calibration.json` 的 `orientation`，与标定在同一步写入；恢复备份时带回备份自己的记录）。
- **在控制台转动画面会先移除相机标定。** 已存另一方向的相机标定时，`POST /api/v1/vision/orientation` 返回 `409 CALIBRATION_WOULD_BE_RETIRED`（`MOTION_BUSY` 等忙碌拒绝在它之前返回）。控制台先发送转动请求；只有 armd 返回 `409 CALIBRATION_WOULD_BE_RETIRED` 时，才请用户确认，执行 WS 命令 `/api/v1/calibration/retire`（需要机械臂控制权和操作员会话），再次发送转动请求。移除成功后控制台立即显示备份名称，之后转动被拒绝或结果不确定时也会显示。以下任一项存在即视为已存相机标定：手眼标定、armd 写入的 rebot-vision 内参、标定得到的主点、与配置不同的抓取点或相机倾角（包括未做手眼标定时在画面中设定的值），或抓取任务覆盖项中的这些值。移除的内容：手眼标定、指尖、悬停验收和用标定板测得的桌面高度；标定写入抓取配置的值（主点、抓取点、相机倾角、焦距、桌面高度）恢复为配置预设值；抓取任务覆盖项中的画面坐标值（抓取点、主点、相机倾角）被删除；rebot-vision 的主点和畸变复位（其焦距保留）；运动学修正、关节零点和 MIT 鉴定保留。回复给出备份名（`backup_id`）。移除成功后若转动被拒绝（例如 `VISION_BUSY`），标定保持移除、画面未转动：可恢复回复中给出的备份，或再次转动。若设置已写入但持久性未知（`CAMERA_CONFIG_DURABILITY_UNKNOWN`），标定已移除，rebot-vision 按新设置重启；重启仍可能失败（`state: failed`）。`GET /api/v1/vision/orientation` 报告 `state: ready` 且 `applied` 为新方向时，新画面才算确认；保留标定的转动（转回记录的方向）也是如此。移除标定和恢复备份需要可用的相机画面：画面只镜像或只翻转、或 rebot-vision 未恢复时，它们返回 `CAMERA_ORIENTATION_UNSUPPORTED` / `VISION_UNAVAILABLE`；把画面转到记录的方向（或 0° / 180°）即可。备份名在移除标定的回复中。转回已存标定的方向时保留标定。
- 恢复备份：`GET /api/v1/calibration` 列出备份；WS 命令 `/api/v1/calibration/restore`、参数 `{"backup": "<名称>"}`（需要机械臂控制权和操作员会话）恢复其中一个，连同它的方向记录。移除标定时的临时目录不会出现在备份列表中，也不能恢复。
- 在别处（reCamera 控制台）转动画面后，抓取、测量和相机坐标系移动会以 `CALIBRATION_ORIENTATION_MISMATCH` 拒绝，直到重新标定或把画面转回。采集和悬停检查在转动后的画面中可用，但若方向不一致来自标定写入的内参记录，rebot-vision 仍保存旧标定的方向时不报告 ArUco 标记位姿：请从「移除相机标定并重新标定」开始（见下文）。
- 没有相机标定时两种方向都使用配置预设值；相机正装而画面为 180° 时，预设几何不正确（请在实际使用的方向下标定相机）。在画面中选取的抓取点（控制台选取工具）以及其他画面坐标的抓取设置（主点、相机倾角，包括抓取任务覆盖项）不是预设值：开启本功能时，写入它们要在请求体根部给出选取时的帧（`generation`：检测帧的 `{instance_id, frame_seq}`，或相机快照的 `{instance_id, camera_epoch, kind: "snapshot"}`），armd 随之记录画面方向（没有标定记录时写入 `grasp_setup.json` 的 `image_orientation`）；它们只在该方向下有效，计为已存相机标定，移除标定时复位。请求自身 `overrides` 中的这些值属于该请求及其图像框的 `generation`。标定应用、以及保留现有抓取任务的恢复（另一工具的备份），会删除方向与新标定不同或方向未知的抓取任务画面坐标覆盖项；这种恢复还会把备份的相机无法在画面中定位的抓取点复位到画面中心，备份不含相机标定时不设主点。无法整体加载的 `grasp_setup.json` 保留可用的字段并记录被丢弃的字段（不再整体退回配置预设）。1.6.7 无法读取带 `image_orientation` 的 `grasp_setup.json`（降级前删除该键）。
- 本版本之前保存的数据（相机标定、抓取设置中的画面坐标值、任务覆盖项）没有方向记录。开启本功能后第一次启动时迁移一次：画面为 0° 时 armd 写入记录 0（`calibration.json` 的 `orientation`、`grasp_setup.json` 的 `image_orientation`）；画面为 180° 时方向保持未知，只能用「移除相机标定并重新标定」解除拒绝。随后 armd 在 `calibration.json` 旁写入标记文件 `camera-orientation-migrated`；此后没有记录的画面坐标数据在任何方向下都按未知处理。在升级前于 180° 标定、又转回 0° 的设备必须重新标定（armd 无法判断）。armd 无法读取的记录，以及未开启本功能时写入的画面坐标值，同样按未知处理（桌面高度等与画面无关的值仍可用）。
- 开启本功能时，任何方向下的标定应用都必须列出其样本（`capture {orientation, generations}`），否则拒绝（`CALIBRATION_CAPTURE_STALE`）。只有所有视图都来自当前相机启动时，存储的标定会话才记录画面方向；来自更早相机启动的样本，只有当同一样本（实例和帧）存在于同一方向下存储的会话中时才接受。本版本之前存储的会话没有记录，不能应用：请重新采集。再次保存会话（向导自动保存）时，armd 此前已记录的样本保留其记录。指尖图像是没有帧号的相机快照：指尖样本给出 armd 在快照上标记的实例和相机代次（`X-Camera-Instance-Id`、`X-Camera-Epoch`），只在该相机代次内有效。实时检测流（`/api/v1/detection/ws`）的每帧带 `instance_id` 和 `frame_seq`。
- 已存内参的方向与画面不一致时，不报告 ArUco 标记位姿（仍报告标记角点）。没有方向记录的内参：预设或已移除的内参（主点在画面中心、无畸变）在 0° 和 180° 都报告位姿；本版本之前写入的标定内参（无记录、已标定的值）只在 0° 报告位姿。
- 在别处转动画面（方向不一致）后，请用「移除相机标定并重新标定」重新标定：它先移除旧标定；若方向不一致来自标定写入的 rebot-vision 内参记录，向导因此重新得到标记位姿（只由抓取设置造成的不一致、内参为预设值时，位姿一直可用）。移除标定只在抓取设置中的桌面高度仍等于标定保存的值（`calibration.json` 的 `table_z_m`）时复位它，只在焦距仍等于保存的内参时复位焦距；之后用 TCP 接触设定的桌面高度保持不变，无论是否做过手眼标定。升级后第一次在 0° 重新标定时，保留记录出现之前写入的抓取任务覆盖项（按 0° 处理）；每次标定应用或恢复的回复列出被删除的任务覆盖项（`dropped_task_overrides`）。能访问 rebot-vision 控制端口的客户端仍可直接写入方向记录（该端口在本版本之前就存在）。
- SDK 和 MCP：开启本功能时，带图像框（`box_norm`、`target.box_norm`）的抓取、抓取试算或测量必须在请求体根部发送来源检测的 `generation: {instance_id, frame_seq}`（多视角测量的 `target.box_norm` 也是如此，不放在 `target` 里）；没有时 armd 返回 `409 CAMERA_GENERATION_REQUIRED`。不带框的请求不需要。标定悬停检查（`/api/v1/action/calib_hover`，新建和恢复的任务）需要其点位所依据的标定板图像的 `generation`。
- 未开启本功能（未设置 `ARMD_CAMERA_ORIENTATION`；安装包为 armd 和 rebot-vision 设置）时：标定应用把方向记为未知（`calibration.json` 的 `orientation: 1`），不预览、不向 rebot-vision 发送方向记录，也不校验 `capture`；rebot-vision 报告 ArUco 位姿时不做方向检查；新标定无法定位的抓取点保持不变，存储的会话不记录方向，图像框不需要 generation，`/api/v1/calibration/retire` 和方向相关路由返回 404，相机快照不带 `X-Camera-*` 头。armd 接受 `capture` 和 `generation` 字段（标定应用、悬停、抓取设置、图像框），但不要求；rebot-vision 的状态、结果和内参格式与本版本之前相同。只含运动学修正的 `calibration.json`（移除标定后留下）在本版本中无论是否开启本功能都有效；1.6.7 不加载它。画面坐标的抓取设置写入（抓取点、主点、相机倾角，包括任务覆盖项）在 `grasp_setup.json` 中保存 `image_orientation: 1`（未知），之后开启本功能启动时不会把该值当作 0°；`GET /api/v1/grasp/setup` 的回复不含 `image_orientation`。1.6.7 忽略 `calibration.json` 的 `orientation`，但不加载带 `image_orientation` 的 `grasp_setup.json`（记录该文件无效并使用配置预设）：降级前删除该键。
- 只镜像或只翻转的画面（在别处设置）会拒绝相机几何计算（`CAMERA_ORIENTATION_UNSUPPORTED`）；控制台提供 0° 或 180°。
- rebot-vision 重启期间拒绝相机几何计算（`VISION_UNAVAILABLE`）；按旧相机规划的动作以 `CAMERA_GENERATION_CHANGED` 结束。
- 接口：`GET`/`POST /api/v1/vision/orientation`、`POST /api/v1/vision/orientation/restart`，观测字段 `camera_orientation`，能力 `camera_orientation`（版本 1）。安装包以 `ARMD_CAMERA_ORIENTATION=on` 启动 armd；未设置时这些路由返回 404。
- 尚未测量：rebot-vision 重启耗时（30 s 预算为占位值）。
