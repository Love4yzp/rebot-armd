# rebot-teleop / rebot-armd 1.6.8 发布说明（草稿）

[English](release_notes_1.6.8.md)

草稿：只填写了相机画面方向一节。下列结果来自主机、mock 和仿真，本节内容未在设备上运行。

## 新功能

### 相机画面方向 0° / 180°

- 「设置 › 相机画面方向」把相机画面设为 0° 或 180°（相机倒装时）。armd 写入 `/userdata/local/camera.conf`（与 reCamera 控制台同一个文件），只重启 rebot-vision，机械臂保持使能。控制台的 rebot-teleop 设置里有同一项（相机分组，画面旋转）。
- **相机标定只在采集时的画面方向下有效。** armd 随标定记录该方向（`calibration.json` 的 `orientation`，与标定在同一步写入；恢复备份时带回备份自己的记录）。
- **在控制台转动画面会移除相机标定**（手眼、抓取主点和抓取点；保留备份，可恢复）。之后请重新标定。转回已存标定的方向时保留标定。
- 在别处（reCamera 控制台）转动画面后，抓取、测量、悬停检查和相机坐标系移动会以 `CALIBRATION_ORIENTATION_MISMATCH` 拒绝，直到重新标定或把画面转回。标定向导在转动后的画面中仍可使用。
- 本版本之前的标定没有方向记录：画面为 0° 时按 0° 处理；画面为 180° 时方向未知，只有重新标定能解除拒绝。在升级前于 180° 标定、又转回 0° 的设备必须重新标定（armd 无法判断）。
- 存储的标定会话记录画面方向；应用时拒绝在另一方向下存储的会话视图。
- 已存内参的方向与画面不一致时，不报告 ArUco 标记位姿（仍报告标记角点）。
- SDK：带图像框（`box_norm`、`target`）但没有 `generation` 的抓取或测量，只在 armd 上次提供检测结果后相机未重启时接受；一个客户端的检测也会放行另一个客户端的无标记框（不区分连接）。
- 只镜像或只翻转的画面（在别处设置）会拒绝相机几何计算（`CAMERA_ORIENTATION_UNSUPPORTED`）；控制台提供 0° 或 180°。
- rebot-vision 重启期间拒绝相机几何计算（`VISION_UNAVAILABLE`）；按旧相机规划的动作以 `CAMERA_GENERATION_CHANGED` 结束。
- 接口：`GET`/`POST /api/v1/vision/orientation`、`POST /api/v1/vision/orientation/restart`，观测字段 `camera_orientation`，能力 `camera_orientation`（版本 1）。安装包以 `ARMD_CAMERA_ORIENTATION=on` 启动 armd；未设置时这些路由返回 404。
- 尚未测量：rebot-vision 重启耗时（30 s 预算为占位值）。
