# DV LAB ROS Desktop Control App

PyQt5 desktop control app for dart configuration, STM32 serial communication, Hikvision camera vision, QR import, and on-device recording.

## Features

- Manage dart entries (`id`, `dartflag`, `yawoffset`, `pitchoffset`) from a touch-oriented UI.
- Send ordered dart configuration frames to STM32 over serial.
- Run Hikvision vision detection and publish positions through ROS2 topics.
- Import dart configuration from QR code JSON (`dart_configs`).
- Record camera preview video to `video/`.

## Runtime Entry and Architecture

- Entrypoint: `main.py`
- Main window: `dart_main_window.py` (`DartMainWindow`)
- Shared ROS runtime: `ros_runtime.py` (`MultiThreadedExecutor` in one process-wide thread)
- Serial transport/protocol: `serial_thread.py`
- Vision capture/detection/recording: `vision_worker.py`
- Serial lock arbitration: `serial_manager.py` (`/tmp/serial_port.lock`, dart send has priority)
- ROS2 message package: `dart_msgs/` (`msg/DartConfig.msg`)

## Prerequisites

- Linux + Python 3
- ROS2 Jazzy (`rclpy`, `std_msgs`, `geometry_msgs`)
- Hikvision MVS SDK installed locally
- Python modules used by runtime code: `PyQt5`, `pyserial`, `opencv-python`, `numpy`, `pyzbar`

Hikvision SDK loader in `lib/MvCameraControl_class.py` requires:

```bash
export MVCAM_COMMON_RUNENV=/opt/MVS/lib
export LD_LIBRARY_PATH="$MVCAM_COMMON_RUNENV/64:$MVCAM_COMMON_RUNENV/32:$LD_LIBRARY_PATH"
```

## Run

Always run from repo root (code uses relative paths such as `param.txt`, `dart_data.json`, `system_config.json`, `./lib`, `video/`).

```bash
source /opt/ros/jazzy/setup.bash
python3 main.py
```

## Configuration

Runtime parameters are in `system_config.json`.

- `ui.window`: title, size, font
- `ui.preview`: preview area size
- `ui.message_box`: message box style sizes
- `serial.baudrate`: STM32 serial baudrate
- `vision.camera_id`, `vision.zoom_factor`
- `vision.record_fps`
- `vision.hik.exposure_time`, `vision.hik.gain`, `vision.hik.pixel_format`
- `vision.lab_threshold.lower/upper`
- `qrcode.camera_id`, `qrcode.timeout`

`system_config.py` deep-merges user config with defaults and auto-creates `system_config.json` if missing.

## Data and Output Files

- `dart_data.json`: persisted dart list edited by UI
- `param.txt`: float offset added to `pos_x` on vision serial send
- `video/`: recorded camera files

## Serial Protocol Quick Reference

- Frame: `0xAA len cmd payload crc8`
- Dart (`cmd=0x98`): `struct.pack('<BBBff', order, dart_id, dartflag, yawoffset, pitchoffset)`
- Vision (`cmd=0x99`): `struct.pack('<ff?', pos_x, pos_y, bool(flag))`
- CRC8 starts at `0xff` using `CRC08_Table` in `serial_thread.py`

## Useful Verification Commands

```bash
python3 qrcode.py
python3 test.py
python3 hik_camera.py
python3 -c "from serial_thread import build_dart_message, build_vision_message; print(build_dart_message(1,1,0,0,0).hex()); print(build_vision_message(0,0,1).hex())"
```

If you edit `dart_msgs/msg/DartConfig.msg`:

```bash
colcon build --packages-select dart_msgs
```

## Notes and Gotchas

- `build/`, `install/`, `log/` are generated artifacts; do not edit manually.
- Keep ROS lifecycle centralized in `ros_runtime`; do not create independent init/shutdown stacks in worker code.
- Vision pipeline assumptions are intentional: `cv2.flip(frame, -1)` -> Gaussian blur -> LAB threshold.
- `qrcode.py` standalone flow only accepts configurations with exactly 4 darts.
