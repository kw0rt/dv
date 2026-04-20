# AGENTS.md

## Repo shape
- Desktop control app: PyQt5 UI + ROS2 nodes + serial protocol + Hikvision camera pipeline.
- Runtime entrypoint is `main.py`; main UI class is `DartMainWindow` in `dart_main_window.py`.
- `dart_msgs/` is a separate ROS2 interface package (`msg/DartConfig.msg`).
- `build/`, `install/`, `log/` are generated colcon artifacts; do not hand-edit.
- No formal lint/typecheck/test config; verification is script-based.

## Environment and startup
- Run from repo root; code uses relative paths (`param.txt`, `dart_data.json`, `system_config.json`, `./lib`, `video/`).
- Source ROS2 Jazzy before ROS scripts: `source /opt/ros/jazzy/setup.bash`.
- Hikvision MVS SDK is required locally: `lib/MvCameraControl_class.py` imports `"$MVCAM_COMMON_RUNENV/64/libMvCameraControl.so"` at import time.
- Ensure `MVCAM_COMMON_RUNENV` (typically `/opt/MVS/lib`) and MVS library paths are exported in `LD_LIBRARY_PATH`.
- Start app: `python3 main.py`.
- Runtime-tunable parameters live in `system_config.json` (UI sizes/fonts, serial baudrate, vision camera/threshold/Hik params, QR camera/timeout, recording FPS); `load_config()` auto-creates defaults if file is missing.

## Useful verification commands
- `python3 qrcode.py` (standalone QR flow; only accepts configs with exactly 4 darts).
- `python3 test.py` (camera acquisition loop).
- `python3 hik_camera.py` (SDK-level camera checks).
- `python3 -c "from serial_thread import build_dart_message, build_vision_message; print(build_dart_message(1,1,0,0,0).hex()); print(build_vision_message(0,0,1).hex())"` (serial frame sanity).
- If editing `dart_msgs/msg/DartConfig.msg`: `colcon build --packages-select dart_msgs`.

## Architecture hotspots
- `main.py`: slim launcher (loads config, creates `QApplication`, starts main window).
- `dart_main_window.py`: UI wiring, serial/vision lifecycle, QR import/apply, ROS UI subscriptions.
- `ros_runtime.py`: process-wide ROS runtime (`MultiThreadedExecutor`) shared by all threads.
- `serial_thread.py`: serial framing (`0xAA len cmd payload crc8`), ROS `SerialNode`, vision queue + send path.
- `vision_worker.py`: `VisionNode` Hikvision capture loop, LAB detection, publishes `/vision/position`, handles recording output to `video/`.
- `serial_manager.py`: file-lock arbitration on `/tmp/serial_port.lock` (dart send has priority).
- `system_config.py`: default config + deep-merge loader for `system_config.json`.

## Non-obvious constraints
- Keep ROS lifecycle centralized through `ros_runtime`; avoid creating separate init/shutdown stacks in worker code.
- `ros_runtime.remove_node(node, destroy=True)` is supported and used by worker/main shutdown paths.
- Vision send path reads `param.txt` on every send and adds it to `pos_x`; file must contain a parseable float.
- Protocol details:
  - Dart `cmd=0x98`: `struct.pack('<BBBff', order, dart_id, dartflag, yawoffset, pitchoffset)`.
  - Vision `cmd=0x99`: `struct.pack('<ff?', pos_x, pos_y, bool(flag))`.
  - CRC8 starts at `0xff` and uses `CRC08_Table` in `serial_thread.py`.
- Vision algorithm assumptions are intentional: `cv2.flip(frame, -1)` -> Gaussian blur -> LAB threshold (defaults `[23,0,121]`..`[255,88,255]`, configurable in `system_config.json`).

## UI conventions to preserve
- Chinese touchscreen-oriented UI (`"微软雅黑"`, large `QMessageBox`, fixed-size controls) is intentional.
- Cross-thread UI updates should stay on Qt signals (`status_signal`, `recv_signal`, `frame_ready`, `record_status`, `recording_state_changed`), not direct widget mutation from workers.
