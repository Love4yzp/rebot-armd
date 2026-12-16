# reBot Teleoperation & Vision

reBot Teleoperation transforms Seeed reCamera SG2002 into an integrated Embodied AI and Robotic Arm controller.

## Features
- **Auto Wi-Fi AP Hotspot**: Broadcasts the `reCamera-Arm-Teleop-XXXX` AP on `wlan1` (XXXX = last 4 hex digits of the Wi-Fi MAC; on the external Wi-Fi's channel while connected to one; default IP `192.168.16.1`) for zero-router phone connection. Set `network.hotspot` to `off` in the settings to disable it (default `on`). `192.168.42.1` is the USB interface (`usb0`) address. Services (`armd` `:8765`, `rebot-vision` `:8001` / `:8090`) listen on all interfaces by default, so any reachable IP works.
- **Built-in vision (rebot-vision)**: H.264 video, YOLO object detection on the SG2002 TPU and ArUco markers, modes Off / YOLO / ArUco / Both chosen in the cockpit. No other camera app is needed; activating another camera app in the console stops this app.
- **YOLO model**: not included in the package; the model already on the device is used (`/userdata/rebot-teleop/models/yolo11n.cvimodel`, else the console's or yolo-detector's yolo11n). Without a model, ArUco still works.
- **reBot B601-DM arm driver**: Damiao motors on the B4 board CAN bus.
- **Mobile Touch Teleoperation**: Multi-touch dual virtual joysticks, 2D kinematic pose visualizer, and keyboard hotkeys.
- **Gravity-compensation hand-guiding and recording**: records synchronized joint observations and actions at 50 Hz to Parquet files (one plain Parquet file per episode, not a LeRobot dataset).
- **Operator PIN**: gravity mode, calibration, detection, saving poses and resetting an E-stop need operator access in the cockpit. Set the PIN (4-12 digits) in this app's settings, group "Operator Access"; when it is empty, armd writes a new random PIN to `/userdata/rebot-teleop/operator.pin` (readable by root only) at every start.
- **Require operator PIN** (`security.operator_auth`, default `on`): `off` starts armd without operator auth, so gravity mode, calibration, detection, saving poses and resetting an E-stop need no PIN and anyone on the network can use them. Use it only for local debugging and turn it back on before deployment; takes effect after a restart of the app. The cockpit header then shows a "PIN off" notice.
