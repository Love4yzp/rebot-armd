# rebot-teleop / rebot-armd 1.6.8 发布说明（草稿）

[English](release_notes_1.6.8.md)

草稿：只填写了相机画面方向一节。下列结果来自主机、mock 和仿真，本节内容未在设备上运行。

## 新功能

### 相机画面方向 0° / 180°

- 「设置 › 相机画面方向」把相机画面设为 0° 或 180°（相机倒装时）。armd 写入 `/userdata/local/camera.conf`（与 reCamera 控制台同一个文件），只重启 rebot-vision，机械臂保持使能。控制台的 rebot-teleop 设置里有同一项（相机分组，画面旋转）。
- **把画面转到 180° 后，请重新标定相机（或转回去）。** 相机标定（手眼、抓取内参和抓取点、ArUco 内参）只在采集时的画面方向下有效。方向不一致时，抓取、测量、悬停检查和相机坐标系移动会被拒绝，错误码 `CALIBRATION_ORIENTATION_MISMATCH`；标定向导可用，并按当前方向记录。
- 本版本之前做的标定没有方向记录，按 0° 处理。在本版本之前通过 reCamera 控制台把画面设为 180° 并在该方向下标定过的设备，需要重新标定。
- 只镜像或只翻转的画面（在别处设置）会拒绝相机几何计算（`CAMERA_ORIENTATION_UNSUPPORTED`）；控制台提供 0° 或 180°。
- rebot-vision 重启期间拒绝相机几何计算（`VISION_UNAVAILABLE`）；按旧相机规划的动作以 `CAMERA_GENERATION_CHANGED` 结束。
- 接口：`GET`/`POST /api/v1/vision/orientation`、`POST /api/v1/vision/orientation/restart`，观测字段 `camera_orientation`，能力 `camera_orientation`（版本 1）。安装包以 `ARMD_CAMERA_ORIENTATION=on` 启动 armd；未设置时这些路由返回 404。
- 尚未测量：rebot-vision 重启耗时（30 s 预算为占位值）。
