import sys
import os
import time
import threading
import cv2
import numpy as np

from rclpy.node import Node
from geometry_msgs.msg import Point
from PyQt5.QtCore import QThread, pyqtSignal
from PyQt5.QtGui import QImage
from ros_runtime import ros_runtime

sys.path.append(os.path.join(os.path.dirname(__file__), "lib"))
from lib.MvCameraControl_class import *
from hik_camera import (
    enum_devices, creat_camera, open_device, set_Value,
    start_grab_and_get_data_size, close_and_destroy_device,
    image_control, HikCameraError
)


# ─── ROS2 视觉节点 ─────────────────────────────────────────────────────────────
class VisionNode(Node):
    """
    ROS2节点：海康相机采集 + LAB绿灯检测
    - 发布话题: /vision/position (geometry_msgs/Point)
        x = pos_x, y = pos_y, z = flag (0.0 or 1.0)
    """

    def __init__(self, camera_id=0, zoom_factor=1.0, vision_config=None):
        super().__init__('vision_node')
        self.camera_id = camera_id
        self.zoom_factor = zoom_factor
        self.vision_config = vision_config or {}
        self._running = False
        self._paused = False

        self.position_pub = self.create_publisher(Point, '/vision/position', 10)

        # LAB阈值（绿色目标）
        lab_cfg = self.vision_config.get("lab_threshold", {})
        lab_lower = lab_cfg.get("lower", [23, 0, 121])
        lab_upper = lab_cfg.get("upper", [255, 88, 255])
        self.lab_lower = np.array(lab_lower, dtype=np.uint8)
        self.lab_upper = np.array(lab_upper, dtype=np.uint8)

        self._init_kalman()

    def _init_kalman(self):
        self.kalman = cv2.KalmanFilter(4, 2)
        self.kalman.measurementMatrix = np.array([[1, 0, 0, 0],
                                                   [0, 1, 0, 0]], np.float32)
        self.kalman.transitionMatrix = np.array([[1, 0, 1, 0],
                                                 [0, 1, 0, 1],
                                                 [0, 0, 1, 0],
                                                 [0, 0, 0, 1]], np.float32)
        self.kalman.processNoiseCov = np.eye(4, dtype=np.float32) * 0.1
        self.kalman.measurementNoiseCov = np.eye(2, dtype=np.float32) * 0.01

    def process_single_image_lab(self, bgr):
        """LAB颜色阈值检测绿色目标"""
        lab = cv2.cvtColor(bgr, cv2.COLOR_BGR2LAB)
        mask = cv2.inRange(lab, self.lab_lower, self.lab_upper)
        kernel = np.ones((5, 5), np.uint8)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        flag, cx, cy = 0, None, None
        vis = bgr.copy()
        if contours:
            largest = max(contours, key=cv2.contourArea)
            x, y, w, h = cv2.boundingRect(largest)
            cx, cy = x + w // 2, y + h // 2
            flag = 1
            cv2.rectangle(vis, (x, y), (x + w, y + h), (0, 255, 0), 2)
            cv2.line(vis, (x, y), (x + w, y + h), (0, 0, 255), 1)
            cv2.line(vis, (x + w, y), (x, y + h), (0, 0, 255), 1)
        return {"contour_vis": vis, "flag": flag, "cx": cx, "cy": cy}

    def publish_position(self, pos_x, pos_y, flag):
        msg = Point()
        msg.x = float(pos_x)
        msg.y = float(pos_y)
        msg.z = float(flag)
        self.position_pub.publish(msg)

    def run_capture_loop(self, frame_callback=None, record_frame_callback=None):
        """
        相机采集主循环，在独立线程中调用。
        frame_callback(QImage): 可选，供Qt主线程显示预览。
        """
        self._running = True
        cam = None
        try:
            deviceList = enum_devices(device=0, device_way=False)
            if deviceList.nDeviceNum == 0:
                self.get_logger().error("视觉：未找到海康相机")
                return

            if self.camera_id >= deviceList.nDeviceNum:
                self.camera_id = 0

            cam, _ = creat_camera(deviceList, self.camera_id, log=False)
            open_device(cam)
            hik_cfg = self.vision_config.get("hik", {})
            exposure_time = hik_cfg.get("exposure_time", 16000)
            gain = hik_cfg.get("gain", 13.0)
            pixel_format = hik_cfg.get("pixel_format", 0x02180014)

            set_Value(cam, param_type="float_value", node_name="ExposureTime", node_value=exposure_time)
            set_Value(cam, param_type="float_value", node_name="Gain", node_value=gain)
            set_Value(cam, param_type="enum_value", node_name="PixelFormat", node_value=pixel_format)
            start_grab_and_get_data_size(cam)

            stParam = MVCC_INTVALUE_EX()
            memset(byref(stParam), 0, sizeof(MVCC_INTVALUE_EX))
            ret = cam.MV_CC_GetIntValueEx("PayloadSize", stParam)
            if ret != 0:
                raise HikCameraError("get payload size fail! ret[0x%x]" % ret)
            nDataSize = stParam.nCurValue
            pData = (c_ubyte * nDataSize)()
            stFrameInfo = MV_FRAME_OUT_INFO_EX()
            memset(byref(stFrameInfo), 0, sizeof(stFrameInfo))

            while self._running:
                if self._paused:
                    time.sleep(0.05)
                    continue

                ret = cam.MV_CC_GetOneFrameTimeout(pData, nDataSize, stFrameInfo, 1000)
                if ret != 0:
                    continue

                frame = image_control(data=np.asarray(pData), stFrameInfo=stFrameInfo)
                if frame is None:
                    continue

                frame = cv2.flip(frame, -1)
                frame = cv2.GaussianBlur(frame, (5, 5), 0)
                height, width = frame.shape[:2]
                origin = (width // 2, height // 2)

                outs = self.process_single_image_lab(frame)
                flag = outs["flag"]
                cx, cy = outs["cx"], outs["cy"]
                display_frame = outs["contour_vis"]

                pos_x, pos_y = 0.0, 0.0
                if flag:
                    pos_x = (cx - origin[0]) * self.zoom_factor
                    pos_y = (origin[1] - cy) * self.zoom_factor
                    text_pos = (max(5, cx + 10), max(20, cy - 10))
                    cv2.putText(display_frame, f"({pos_x:.1f}, {pos_y:.1f})",
                                text_pos, cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)

                # 发布ROS2话题
                self.publish_position(pos_x, pos_y, flag)

                # 回调Qt预览
                if frame_callback:
                    try:
                        rgb = cv2.cvtColor(display_frame, cv2.COLOR_BGR2RGB)
                        h, w = rgb.shape[:2]
                        qimg = QImage(rgb.data, w, h, 3 * w, QImage.Format_RGB888).copy()
                        frame_callback(qimg)
                    except Exception:
                        pass

                if record_frame_callback:
                    try:
                        record_frame_callback(display_frame)
                    except Exception:
                        pass

        except HikCameraError as e:
            self.get_logger().error(f"视觉：海康相机错误 - {e}")
        except Exception as e:
            self.get_logger().error(f"视觉：未知错误 - {e}")
        finally:
            if cam:
                try:
                    close_and_destroy_device(cam)
                except Exception as e:
                    self.get_logger().error(f"视觉：关闭相机失败 - {e}")
            self._running = False

    def pause(self):
        self._paused = True

    def resume(self):
        self._paused = False

    def stop(self):
        self._running = False
        self._paused = False


# ─── QThread 包装器（供 PyQt5 主窗口使用）────────────────────────────────────
class VisionWorker(QThread):
    """
    将 VisionNode 包装进 QThread：
    - run() 中注册到全局 ros_runtime 并运行相机采集循环
    - frame_ready 信号桥接到 Qt 主线程显示预览
    """
    frame_ready = pyqtSignal(object)
    record_status = pyqtSignal(str)
    recording_state_changed = pyqtSignal(bool)

    def __init__(self, serial_thread=None, camera_id=0, zoom_factor=1.0, vision_config=None, parent=None):
        super().__init__(parent)
        self.serial_thread = serial_thread  # 保留兼容，视觉坐标现通过ROS2话题传递
        self.camera_id = camera_id
        self.zoom_factor = zoom_factor
        self.vision_config = vision_config or {}
        self.node = None
        self._node_ready = threading.Event()
        self._stop_requested = threading.Event()
        self._record_lock = threading.RLock()
        self._recording_requested = False
        self._video_writer = None
        self._record_file_path = None
        self._record_fps = float(self.vision_config.get("record_fps", 20.0))

    def run(self):
        self._stop_requested.clear()
        self._node_ready.clear()

        try:
            ros_runtime.start()

            if self._stop_requested.is_set():
                return

            self.node = VisionNode(
                camera_id=self.camera_id,
                zoom_factor=self.zoom_factor,
                vision_config=self.vision_config,
            )
            ros_runtime.add_node(self.node)
            self._node_ready.set()

            if self._stop_requested.is_set() and self.node:
                self.node.stop()

            # 采集循环（阻塞直到stop）
            self.node.run_capture_loop(
                frame_callback=self.frame_ready.emit,
                record_frame_callback=self._write_record_frame,
            )
        finally:
            self.stop_recording(emit_status=False)
            if self.node:
                ros_runtime.remove_node(self.node, destroy=True)
                self.node = None
            self._node_ready.clear()

    def _next_record_path(self):
        base_dir = os.path.abspath(os.path.dirname(__file__))
        video_dir = os.path.join(base_dir, "video")
        os.makedirs(video_dir, exist_ok=True)
        now = time.time()
        stamp = time.strftime("%Y%m%d_%H%M%S", time.localtime(now))
        millis = int((now - int(now)) * 1000)
        return os.path.join(video_dir, f"hik_{stamp}_{millis:03d}.mp4")

    def _ensure_video_writer_locked(self, frame):
        if not self._recording_requested:
            return None

        if self._video_writer is not None:
            return self._video_writer

        height, width = frame.shape[:2]
        file_path = self._record_file_path
        if not file_path:
            file_path = self._next_record_path()

        writer = cv2.VideoWriter(
            file_path,
            cv2.VideoWriter_fourcc(*"mp4v"),
            self._record_fps,
            (width, height),
        )

        if not writer.isOpened():
            alt_path = os.path.splitext(file_path)[0] + ".avi"
            writer = cv2.VideoWriter(
                alt_path,
                cv2.VideoWriter_fourcc(*"XVID"),
                self._record_fps,
                (width, height),
            )
            if writer.isOpened():
                file_path = alt_path

        if not writer.isOpened():
            self._recording_requested = False
            self._record_file_path = None
            self.record_status.emit("录制启动失败：无法创建视频文件")
            self.recording_state_changed.emit(False)
            return None

        self._video_writer = writer
        self._record_file_path = file_path
        self.record_status.emit(f"开始录制：{file_path}")
        return self._video_writer

    def _write_record_frame(self, frame):
        with self._record_lock:
            writer = self._ensure_video_writer_locked(frame)

        if writer is None:
            return

        try:
            writer.write(frame)
        except Exception as e:
            self.record_status.emit(f"录制写入失败: {e}")
            self.stop_recording()

    def is_recording(self):
        with self._record_lock:
            return self._recording_requested

    def start_recording(self):
        if not self.isRunning():
            self.record_status.emit("视觉未运行，无法开始录制")
            return False

        self._node_ready.wait(timeout=1.0)

        with self._record_lock:
            if self._recording_requested:
                return True

            try:
                self._record_file_path = self._next_record_path()
            except Exception as e:
                self.record_status.emit(f"创建视频目录失败: {e}")
                return False

            self._recording_requested = True
            self._video_writer = None

        self.recording_state_changed.emit(True)
        return True

    def stop_recording(self, emit_status=True):
        with self._record_lock:
            was_recording = self._recording_requested or self._video_writer is not None
            writer = self._video_writer
            file_path = self._record_file_path
            self._recording_requested = False
            self._video_writer = None
            self._record_file_path = None

        if writer:
            try:
                writer.release()
            except Exception:
                pass

        if was_recording:
            self.recording_state_changed.emit(False)
            if emit_status:
                if file_path:
                    self.record_status.emit(f"录制已保存：{file_path}")
                else:
                    self.record_status.emit("录制已停止")

        return was_recording

    def pause(self):
        self._node_ready.wait(timeout=1.0)
        if self.node:
            self.node.pause()

    def resume(self):
        self._node_ready.wait(timeout=1.0)
        if self.node:
            self.node.resume()

    def stop(self):
        self._stop_requested.set()
        self.stop_recording(emit_status=False)
        self._node_ready.wait(timeout=0.5)
        if self.node:
            self.node.stop()
