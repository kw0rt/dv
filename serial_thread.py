import struct
import time
import queue
import threading

from rclpy.node import Node
from std_msgs.msg import String
from geometry_msgs.msg import Point
from PyQt5.QtCore import QThread, pyqtSignal

import serial
from serial_manager import serial_manager
from ros_runtime import ros_runtime

# ─── CRC-8 ───────────────────────────────────────────────────────────────────
CRC08_Table = [
    0x00, 0x5e, 0xbc, 0xe2, 0x61, 0x3f, 0xdd, 0x83, 0xc2, 0x9c, 0x7e, 0x20, 0xa3, 0xfd, 0x1f, 0x41,
    0x9d, 0xc3, 0x21, 0x7f, 0xfc, 0xa2, 0x40, 0x1e, 0x5f, 0x01, 0xe3, 0xbd, 0x3e, 0x60, 0x82, 0xdc,
    0x23, 0x7d, 0x9f, 0xc1, 0x42, 0x1c, 0xfe, 0xa0, 0xe1, 0xbf, 0x5d, 0x03, 0x80, 0xde, 0x3c, 0x62,
    0xbe, 0xe0, 0x02, 0x5c, 0xdf, 0x81, 0x63, 0x3d, 0x7c, 0x22, 0xc0, 0x9e, 0x1d, 0x43, 0xa1, 0xff,
    0x46, 0x18, 0xfa, 0xa4, 0x27, 0x79, 0x9b, 0xc5, 0x84, 0xda, 0x38, 0x66, 0xe5, 0xbb, 0x59, 0x07,
    0xdb, 0x85, 0x67, 0x39, 0xba, 0xe4, 0x06, 0x58, 0x19, 0x47, 0xa5, 0xfb, 0x78, 0x26, 0xc4, 0x9a,
    0x65, 0x3b, 0xd9, 0x87, 0x04, 0x5a, 0xb8, 0xe6, 0xa7, 0xf9, 0x1b, 0x45, 0xc6, 0x98, 0x7a, 0x24,
    0xf8, 0xa6, 0x44, 0x1a, 0x99, 0xc7, 0x25, 0x7b, 0x3a, 0x64, 0x86, 0xd8, 0x5b, 0x05, 0xe7, 0xb9,
    0x8c, 0xd2, 0x30, 0x6e, 0xed, 0xb3, 0x51, 0x0f, 0x4e, 0x10, 0xf2, 0xac, 0x2f, 0x71, 0x93, 0xcd,
    0x11, 0x4f, 0xad, 0xf3, 0x70, 0x2e, 0xcc, 0x92, 0xd3, 0x8d, 0x6f, 0x31, 0xb2, 0xec, 0x0e, 0x50,
    0xaf, 0xf1, 0x13, 0x4d, 0xce, 0x90, 0x72, 0x2c, 0x6d, 0x33, 0xd1, 0x8f, 0x0c, 0x52, 0xb0, 0xee,
    0x32, 0x6c, 0x8e, 0xd0, 0x53, 0x0d, 0xef, 0xb1, 0xf0, 0xae, 0x4c, 0x12, 0x91, 0xcf, 0x2d, 0x73,
    0xca, 0x94, 0x76, 0x28, 0xab, 0xf5, 0x17, 0x49, 0x08, 0x56, 0xb4, 0xea, 0x69, 0x37, 0xd5, 0x8b,
    0x57, 0x09, 0xeb, 0xb5, 0x36, 0x68, 0x8a, 0xd4, 0x95, 0xcb, 0x29, 0x77, 0xf4, 0xaa, 0x48, 0x16,
    0xe9, 0xb7, 0x55, 0x0b, 0x88, 0xd6, 0x34, 0x6a, 0x2b, 0x75, 0x97, 0xc9, 0x4a, 0x14, 0xf6, 0xa8,
    0x74, 0x2a, 0xc8, 0x96, 0x15, 0x4b, 0xa9, 0xf7, 0xb6, 0xe8, 0x0a, 0x54, 0xd7, 0x89, 0x6b, 0x35,
]

HEADER = 0xAA
CMD_ID_DART_DATA_RX = 0x98
CMD_ID_ROCKET_DATA_RX = 0x99


def crc8(data: bytes) -> int:
    crc = 0xff
    for b in data:
        crc = CRC08_Table[crc ^ b]
    return crc


def pack_dart_data(order, dart_id, dartflag, yawoffset, pitchoffset):
    return struct.pack('<BBBff', order, dart_id, dartflag, yawoffset, pitchoffset)


def build_dart_message(order, dart_id, dartflag, yawoffset, pitchoffset):
    data_bytes = pack_dart_data(order, dart_id, dartflag, yawoffset, pitchoffset)
    length = len(data_bytes) + 4
    crc = crc8(struct.pack('<BBB', HEADER, length, CMD_ID_DART_DATA_RX) + data_bytes)
    return struct.pack('<BBB', HEADER, length, CMD_ID_DART_DATA_RX) + data_bytes + struct.pack('<B', crc)


def pack_vision_data(pos_x, pos_y, flag):
    return struct.pack('<ff?', pos_x, pos_y, bool(flag))


def build_vision_message(pos_x, pos_y, flag):
    data_bytes = pack_vision_data(pos_x, pos_y, flag)
    length = len(data_bytes) + 4
    crc = crc8(struct.pack('<BBB', HEADER, length, CMD_ID_ROCKET_DATA_RX) + data_bytes)
    return struct.pack('<BBB', HEADER, length, CMD_ID_ROCKET_DATA_RX) + data_bytes + struct.pack('<B', crc)


def read_txt_data():
    with open('param.txt', 'r', encoding='UTF-8') as file:
        data = file.read().strip()
    return float(data)


# ─── ROS2 串口节点 ─────────────────────────────────────────────────────────────
class SerialNode(Node):
    """
    ROS2节点：管理串口通信
    - 发布话题: /serial/status (std_msgs/String) — 串口状态与日志
    - 发布话题: /serial/recv  (std_msgs/String) — 接收到的原始数据
    - 订阅话题: /vision/position (geometry_msgs/Point) — 视觉坐标，x/y/z(flag)
    """

    def __init__(self, port, baudrate=115200):
        super().__init__('serial_node')
        self.port = port
        self.baudrate = baudrate
        self.ser = None
        self.is_running = False
        self.is_connected = False
        self.vision_queue = queue.Queue(maxsize=5)
        self._last_visual_blocked_log_at = 0.0

        # 发布器
        self.status_pub = self.create_publisher(String, '/serial/status', 10)
        self.recv_pub = self.create_publisher(String, '/serial/recv', 10)

        # 订阅视觉坐标（由VisionNode发布）
        self.vision_sub = self.create_subscription(
            Point, '/vision/position', self._on_vision_msg, 10)

    def _publish_status(self, text):
        msg = String()
        msg.data = text
        self.status_pub.publish(msg)

    def _publish_recv(self, text):
        msg = String()
        msg.data = text
        self.recv_pub.publish(msg)

    def _on_vision_msg(self, msg):
        """订阅视觉坐标，放入队列供串口线程发送"""
        try:
            self.vision_queue.put_nowait((msg.x, msg.y, bool(msg.z)))
        except queue.Full:
            pass

    def connect(self):
        """打开串口"""
        try:
            self.ser = serial.Serial(port=self.port, baudrate=self.baudrate, timeout=0.1)
            self.is_connected = True
            self.is_running = True
            self._publish_status(f"串口连接成功：{self.port}")
            return True
        except Exception as e:
            self._publish_status(f"串口连接失败：{e}")
            return False

    def spin_serial(self):
        """串口收发主循环，在独立线程中调用"""
        while self.is_running and self.is_connected:
            try:
                # 接收
                if self.ser and self.ser.in_waiting > 0:
                    recv = self.ser.read_all()
                    try:
                        text = recv.decode('utf-8', errors='ignore').strip()
                        if text:
                            self._publish_recv(f"接收：{text}")
                    except Exception:
                        pass

                # 处理视觉队列（非阻塞）
                try:
                    pos_x, pos_y, flag = self.vision_queue.get_nowait()
                except queue.Empty:
                    pos_x = pos_y = flag = None

                if pos_x is not None:
                    if serial_manager.acquire_for_visual():
                        try:
                            if self.ser and self.ser.is_open:
                                param = read_txt_data()
                                msg = build_vision_message(pos_x + param, pos_y, flag)
                                self.ser.write(msg)
                                self._publish_status(
                                    f"视觉数据发送: ({pos_x:.1f},{pos_y:.1f}) flag={flag}")
                        except Exception as e:
                            self._publish_status(f"视觉发送失败: {e}")
                        finally:
                            serial_manager.release_visual()
                    else:
                        now = time.time()
                        if now - self._last_visual_blocked_log_at > 0.5:
                            self._publish_status("视觉发送被阻止（飞镖占用）")
                            self._last_visual_blocked_log_at = now

                time.sleep(0.01)
            except Exception as e:
                self._publish_status(f"串口线程错误：{e}")
                break

        self._close_serial()

    def _close_serial(self):
        self.is_running = False
        self.is_connected = False
        if self.ser and self.ser.is_open:
            try:
                self.ser.close()
            except Exception:
                pass
        self._publish_status("串口已关闭")

    def stop(self):
        self.is_running = False

    def send_dart_data(self, order, dart_id, dartflag, yawoffset, pitchoffset):
        """飞镖优先发送，直接调用（主线程或UI线程）"""
        acquired = False
        try:
            if not self.is_connected or not self.ser:
                self._publish_status("串口未连接")
                return False
            if not serial_manager.acquire_for_dart(timeout=3):
                self._publish_status("飞镖获取串口失败（被占用）")
                return False
            acquired = True
            try:
                msg = build_dart_message(order, dart_id, dartflag, yawoffset, pitchoffset)
                self.ser.write(msg)
                dart_type = "有控" if dartflag == 1 else "无控"
                info = f"第{order}发: ID{dart_id}({dart_type})"
                if dartflag == 0:
                    info += f" Y:{yawoffset} P:{pitchoffset}"
                self._publish_status(f"发送飞镖: {info}")
                time.sleep(0.02)
            finally:
                if acquired:
                    serial_manager.release_dart()
            return True
        except Exception as e:
            self._publish_status(f"发送失败：{e}")
            if acquired:
                serial_manager.release_dart()
            return False

    def enqueue_vision_message(self, pos_x, pos_y, flag):
        """供外部直接入队（兼容旧接口）"""
        try:
            self.vision_queue.put_nowait((pos_x, pos_y, flag))
            return True
        except Exception:
            return False


# ─── QThread 包装器（供 PyQt5 主窗口使用）────────────────────────────────────
class SerialThread(QThread):
    """
    将 SerialNode 包装进 QThread：
    - 在 run() 中由全局 ros_runtime 调度 SerialNode + 串口收发循环
    - 通过 pyqtSignal 将 ROS2 话题回调桥接到 Qt 主线程
    """
    status_signal = pyqtSignal(str)
    recv_signal = pyqtSignal(str)

    def __init__(self, port, baudrate=115200):
        super().__init__()
        self.port = port
        self.baudrate = baudrate
        self.node = None
        self.is_connected = False
        self._serial_loop_thread = None
        self._stop_requested = threading.Event()
        self._node_ready = threading.Event()

    def run(self):
        self._stop_requested.clear()
        self._node_ready.clear()

        try:
            ros_runtime.start()

            if self._stop_requested.is_set():
                return

            self.node = SerialNode(self.port, self.baudrate)
            ros_runtime.add_node(self.node)
            self._node_ready.set()

            # 桥接 ROS2 发布到 Qt 信号（通过定时器轮询话题回调）
            # 用订阅者把自己发布的状态再订阅回来，转发给Qt信号
            self.node.create_subscription(
                String, '/serial/status',
                lambda msg: self.status_signal.emit(msg.data), 10)
            self.node.create_subscription(
                String, '/serial/recv',
                lambda msg: self.recv_signal.emit(msg.data), 10)

            if self._stop_requested.is_set():
                self.node.stop()

            if not self.node.connect():
                return
            self.is_connected = True

            # 串口收发循环在独立线程
            self._serial_loop_thread = threading.Thread(
                target=self.node.spin_serial,
                daemon=True,
                name="serial-node-loop",
            )
            self._serial_loop_thread.start()

            while (
                self.node
                and self.node.is_running
                and self.node.is_connected
                and not self._stop_requested.is_set()
            ):
                time.sleep(0.05)

            if self.node and self._stop_requested.is_set():
                self.node.stop()

            if self._serial_loop_thread and self._serial_loop_thread.is_alive():
                self._serial_loop_thread.join(timeout=1.5)
        finally:
            self.is_connected = False

            if self._serial_loop_thread and self._serial_loop_thread.is_alive():
                self._serial_loop_thread.join(timeout=0.5)
            self._serial_loop_thread = None

            self._node_ready.clear()
            if self.node:
                ros_runtime.remove_node(self.node, destroy=True)
                self.node = None

    def stop(self):
        self._stop_requested.set()
        self._node_ready.wait(timeout=0.5)
        if self.node:
            self.node.stop()
        self.is_connected = False

    def send_dart_data(self, order, dart_id, dartflag, yawoffset, pitchoffset):
        if self.node:
            ok = self.node.send_dart_data(order, dart_id, dartflag, yawoffset, pitchoffset)
            self.is_connected = bool(self.node.is_connected)
            return ok
        self.is_connected = False
        return False

    def enqueue_vision_message(self, pos_x, pos_y, flag):
        if self.node:
            return self.node.enqueue_vision_message(pos_x, pos_y, flag)
        return False
