# DV LAB ROS 桌面控制应用

基于 PyQt5 的桌面控制应用，用于飞镖配置管理、STM32 串口通信、海康相机视觉处理、二维码导入以及设备端录像。

## 功能特性

- 通过触屏友好的界面管理飞镖条目（`id`、`dartflag`、`yawoffset`、`pitchoffset`）。
- 通过串口将有序的飞镖配置帧发送至 STM32。
- 运行海康视觉检测并通过 ROS2 话题发布位置信息。
- 从二维码 JSON 数据（`dart_configs`）导入飞镖配置。
- 将相机预览视频录制到 `video/` 目录。

## 运行入口与架构

- 入口文件：`main.py`
- 主窗口：`dart_main_window.py`（`DartMainWindow`）
- 共享 ROS 运行时：`ros_runtime.py`（进程内单线程的 `MultiThreadedExecutor`）
- 串口传输与协议处理：`serial_thread.py`
- 视觉采集 / 检测 / 录制：`vision_worker.py`
- 串口锁仲裁：`serial_manager.py`（使用 `/tmp/serial_port.lock`，飞镖数据发送具有优先级）
- ROS2 消息包：`dart_msgs/`（`msg/DartConfig.msg`）

## 环境要求

- Linux + Python 3
- ROS2 Jazzy（`rclpy`、`std_msgs`、`geometry_msgs`）
- 本地安装海康 MVS SDK
- 运行时所需的 Python 模块：`PyQt5`、`pyserial`、`opencv-python`、`numpy`、`pyzbar`

`lib/MvCameraControl_class.py` 中的海康 SDK 加载器需要设置以下环境变量：

```bash
export MVCAM_COMMON_RUNENV=/opt/MVS/lib
export LD_LIBRARY_PATH="$MVCAM_COMMON_RUNENV/64:$MVCAM_COMMON_RUNENV/32:$LD_LIBRARY_PATH"
```

## 运行方式

务必从仓库根目录运行（代码中使用了相对路径，如 `param.txt`、`dart_data.json`、`system_config.json`、`./lib`、`video/`）。

```bash
source /opt/ros/jazzy/setup.bash
python3 main.py
```

## 配置文件

运行时参数存放在 `system_config.json` 中。

- `ui.window`：窗口标题、尺寸、字体
- `ui.preview`：预览区域尺寸
- `ui.message_box`：消息框样式尺寸
- `serial.baudrate`：STM32 串口波特率
- `vision.camera_id`、`vision.zoom_factor`
- `vision.record_fps`
- `vision.hik.exposure_time`、`vision.hik.gain`、`vision.hik.pixel_format`
- `vision.lab_threshold.lower/upper`
- `qrcode.camera_id`、`qrcode.timeout`

`system_config.py` 会将用户配置与默认值深度合并，若 `system_config.json` 不存在则自动创建。

## 数据与输出文件

- `dart_data.json`：UI 编辑后持久化保存的飞镖列表
- `param.txt`：视觉数据通过串口发送时叠加到 `pos_x` 的浮点数偏移量
- `video/`：录制的相机视频文件

## 串口协议简要说明

- 帧格式：`0xAA len cmd payload crc8`
- 飞镖指令（`cmd=0x98`）：`struct.pack('<BBBff', order, dart_id, dartflag, yawoffset, pitchoffset)`
- 视觉指令（`cmd=0x99`）：`struct.pack('<ff?', pos_x, pos_y, bool(flag))`
- CRC8 校验初始值为 `0xff`，使用 `serial_thread.py` 中的 `CRC08_Table` 表计算

## 常用验证命令

```bash
python3 qrcode.py
python3 test.py
python3 hik_camera.py
python3 -c "from serial_thread import build_dart_message, build_vision_message; print(build_dart_message(1,1,0,0,0).hex()); print(build_vision_message(0,0,1).hex())"
```

若修改了 `dart_msgs/msg/DartConfig.msg` 文件：

```bash
colcon build --packages-select dart_msgs
```

## 注意事项

- `build/`、`install/`、`log/` 为构建过程中生成的目录，请勿手动编辑。
- ROS 生命周期管理统一集中在 `ros_runtime` 模块中处理；请勿在工作线程代码中自行调用初始化或关闭堆栈。
- 视觉处理流程的特定假设如下：`cv2.flip(frame, -1)` -> 高斯模糊 -> LAB 色彩空间阈值分割。
- `qrcode.py` 独立运行流程仅接受包含恰好 4 个飞镖的配置数据。