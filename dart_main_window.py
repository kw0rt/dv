import time

import rclpy
from std_msgs.msg import String

from PyQt5.QtWidgets import (QMainWindow, QTableWidget, QTableWidgetItem,
                             QPushButton, QVBoxLayout, QWidget,
                             QMessageBox, QHBoxLayout, QLabel, QComboBox)
from PyQt5.QtCore import Qt, pyqtSignal, QObject
from PyQt5.QtGui import QFont, QPixmap

from serial_thread import SerialThread
from vision_worker import VisionWorker
from qr_scanner import scan_qr_once
from dart_system_helpers import DartDataManager, DartEditDialog
from ros_runtime import ros_runtime


# ─── ROS2→Qt 信号桥接器 ───────────────────────────────────────────────────────
class RosBridge(QObject):
    """在主线程中接收ROS2话题回调，转发为Qt信号"""
    status_received = pyqtSignal(str)


class DartMainWindow(QMainWindow):
    def __init__(self, config=None):
        super().__init__()
        self.config = config or {}
        self.ui_config = self.config.get("ui", {})
        self.serial_config = self.config.get("serial", {})
        self.vision_config = self.config.get("vision", {})
        self.qrcode_config = self.config.get("qrcode", {})

        window_cfg = self.ui_config.get("window", {})
        win_w, win_h = window_cfg.get("size", [900, 500])
        font_family = window_cfg.get("font_family", "微软雅黑")
        font_size = int(window_cfg.get("font_size", 2))

        self.setWindowTitle(window_cfg.get("title", "飞镖信息管理与STM32通信系统"))
        self.setFixedSize(int(win_w), int(win_h))
        self.setFont(QFont(font_family, font_size))

        self.dart_data = DartDataManager.load_data()
        self.selected_darts = [None, None, None, None]
        self.serial_thread = None
        self.vision_worker = None
        self.transfer_area = None
        self._is_recording = False

        # ROS2 主节点（用于主窗口订阅状态话题）
        self._ros_bridge = RosBridge()
        self._ros_bridge.status_received.connect(self.update_log)
        self._init_ros_main_node()

        self.init_ui()
        self.update_table()
        self.scan_serial_ports()

    def _init_ros_main_node(self):
        """初始化主窗口ROS2节点，订阅串口状态话题"""
        ros_runtime.start()
        self._main_node = rclpy.create_node('dart_ui_node')
        self._main_node.create_subscription(
            String, '/serial/status',
            lambda msg: self._ros_bridge.status_received.emit(msg.data), 10)
        self._main_node.create_subscription(
            String, '/serial/recv',
            lambda msg: self._ros_bridge.status_received.emit(msg.data), 10)
        ros_runtime.add_node(self._main_node)

    def init_ui(self):
        window_cfg = self.ui_config.get("window", {})
        preview_cfg = self.ui_config.get("preview", {})
        font_family = window_cfg.get("font_family", "微软雅黑")

        central_widget = QWidget()
        self.setCentralWidget(central_widget)
        main_layout = QVBoxLayout(central_widget)

        title_label = QLabel("飞镖信息管理面板")
        title_label.setFont(QFont(font_family, 2, QFont.Bold))
        title_label.setAlignment(Qt.AlignCenter)
        title_label.setFixedHeight(10)
        main_layout.addWidget(title_label)

        # 表格
        self.table = QTableWidget()
        self.table.setColumnCount(4)
        self.table.setHorizontalHeaderLabels(["飞镖编号", "镖类型", "yawoffset", "pitchoffset"])
        self.table.horizontalHeader().setStretchLastSection(True)
        self.table.setSelectionBehavior(QTableWidget.SelectRows)
        self.table.setColumnWidth(0, 180)
        self.table.setColumnWidth(1, 250)
        self.table.setColumnWidth(2, 180)
        self.table.setColumnWidth(3, 180)
        self.table.setFixedHeight(150)
        main_layout.addWidget(self.table)

        # 上场顺序按钮
        order_layout = QHBoxLayout()
        order_label = QLabel("设置上场顺序：")
        order_label.setFont(QFont(font_family, 2))
        order_layout.addWidget(order_label)
        self.order_btns = []
        for i in range(4):
            btn = QPushButton(f"第{i + 1}发")
            btn.setFont(QFont(font_family, 10))
            btn.setMinimumHeight(20)
            btn.clicked.connect(lambda _, idx=i: self.set_order(idx))
            self.order_btns.append(btn)
            order_layout.addWidget(btn)
        main_layout.addLayout(order_layout)

        self.selected_label = QLabel("已选上场顺序：1:无  2:无  3:无  4:无")
        self.selected_label.setFont(QFont(font_family, 10))
        self.selected_label.setStyleSheet("background-color: #f0f0f0; padding: 5px; border-radius: 3px;")
        self.selected_label.setMinimumHeight(25)
        main_layout.addWidget(self.selected_label)

        # 新增/编辑/删除
        btn_layout = QHBoxLayout()
        self.add_btn = QPushButton("新增飞镖")
        self.edit_btn = QPushButton("编辑飞镖")
        self.del_btn = QPushButton("删除飞镖")
        self.clear_btn = QPushButton("清空顺序")
        self.send_btn = QPushButton("发送顺序")
        for btn in [self.add_btn, self.edit_btn, self.del_btn, self.clear_btn, self.send_btn]:
            btn.setFont(QFont(font_family, 8))
            btn.setMinimumHeight(25)
            btn.setMinimumWidth(20)
        self.add_btn.clicked.connect(self.add_dart)
        self.edit_btn.clicked.connect(self.edit_dart)
        self.del_btn.clicked.connect(self.delete_dart)
        self.clear_btn.clicked.connect(self.clear_order)
        self.send_btn.clicked.connect(self.send_order_to_STM32)
        btn_layout.addWidget(self.add_btn)
        btn_layout.addWidget(self.edit_btn)
        btn_layout.addWidget(self.del_btn)
        btn_layout.addWidget(self.clear_btn)
        btn_layout.addWidget(self.send_btn)
        main_layout.addLayout(btn_layout)

        # 串口与视觉控制区
        comm_layout = QVBoxLayout()
        comm_label = QLabel("串口与外设控制")
        comm_label.setFont(QFont(font_family, 2, QFont.Bold))
        comm_layout.addWidget(comm_label)

        serial_row = QHBoxLayout()
        self.port_combo = QComboBox()
        self.port_combo.setFont(QFont(font_family, 12))
        self.port_combo.setMinimumHeight(15)
        self.scan_ports_btn = QPushButton("刷新端口")
        self.scan_ports_btn.setFont(QFont(font_family, 12))
        self.scan_ports_btn.setMinimumHeight(15)
        self.scan_ports_btn.clicked.connect(self.scan_serial_ports)
        self.connect_btn = QPushButton("连接STM32")
        self.connect_btn.setFont(QFont(font_family, 12))
        self.connect_btn.setMinimumHeight(15)
        self.disconnect_btn = QPushButton("断开连接")
        self.disconnect_btn.setFont(QFont(font_family, 12))
        self.disconnect_btn.setMinimumHeight(15)
        self.connect_btn.clicked.connect(self.connect_stm32)
        self.disconnect_btn.clicked.connect(self.disconnect_stm32)
        self.disconnect_btn.setEnabled(False)
        serial_row.addWidget(QLabel("端口："))
        serial_row.addWidget(self.port_combo, 1)
        serial_row.addWidget(self.scan_ports_btn)
        serial_row.addWidget(self.connect_btn)
        serial_row.addWidget(self.disconnect_btn)
        comm_layout.addLayout(serial_row)

        # 视觉与二维码控制
        io_row = QHBoxLayout()
        self.start_vision_btn = QPushButton("启动视觉")
        self.stop_vision_btn = QPushButton("停止视觉")
        self.record_btn = QPushButton("开始录制")
        self.scan_qr_btn = QPushButton("扫码导入")
        self.apply_transfer_btn = QPushButton("应用传递区到选中顺序")
        for btn in [self.start_vision_btn, self.stop_vision_btn, self.record_btn, self.scan_qr_btn, self.apply_transfer_btn]:
            btn.setFont(QFont(font_family, 16))
            btn.setMinimumHeight(25)
            btn.setMinimumWidth(160)
        self.start_vision_btn.clicked.connect(self.start_vision)
        self.stop_vision_btn.clicked.connect(self.stop_vision)
        self.record_btn.clicked.connect(self.toggle_recording)
        self.scan_qr_btn.clicked.connect(self.on_scan_qr)
        self.apply_transfer_btn.clicked.connect(self.apply_transfer_to_selected)
        self.stop_vision_btn.setEnabled(False)
        self.record_btn.setEnabled(False)
        io_row.addWidget(self.start_vision_btn)
        io_row.addWidget(self.stop_vision_btn)
        io_row.addWidget(self.record_btn)
        io_row.addWidget(self.scan_qr_btn)
        io_row.addWidget(self.apply_transfer_btn)
        comm_layout.addLayout(io_row)
        main_layout.addLayout(comm_layout)

        # 预览区
        vision_container = QWidget()
        vision_layout = QHBoxLayout(vision_container)

        self.preview_label = QLabel("视觉识别")
        preview_w, preview_h = preview_cfg.get("size", [500, 150])
        self.preview_label.setFixedSize(int(preview_w), int(preview_h))
        self.preview_label.setStyleSheet("""
             background-color: #000;
             color: #fff;
             border: 2px solid #666;
             border-radius: 5px;
         """)
        self.preview_label.setAlignment(Qt.AlignCenter)
        vision_layout.addWidget(self.preview_label, 2)

        right_panel = QWidget()
        right_layout = QVBoxLayout(right_panel)
        right_layout.setContentsMargins(0, 0, 0, 0)
        right_layout.setSpacing(0)
        self.transfer_label = QLabel("传递区：空")
        self.transfer_label.setFont(QFont(font_family, 8))
        self.transfer_label.setMinimumHeight(140)
        self.transfer_label.setStyleSheet("""
            background-color:#f8f8f8;
            padding:2px;
            border: 1px solid #ddd;
            border-radius: 2px;
            margin-top: 0px;
        """)
        right_layout.addWidget(self.transfer_label)

        self.log_text = QLabel("通信日志：等待连接...")
        self.log_text.setMinimumHeight(30)
        self.log_text.setStyleSheet("background-color: #f0f0f0; padding: 5px; border-radius: 3px;")
        right_layout.addWidget(self.log_text)
        vision_layout.addWidget(right_panel, 1)
        main_layout.addWidget(vision_container)

    # ------- 表格与数据操作 -------
    def update_table(self):
        self.table.setRowCount(len(self.dart_data))
        for row, dart in enumerate(self.dart_data):
            self.table.setItem(row, 0, QTableWidgetItem(str(dart["id"])))
            dart_type = "有控镖" if dart["dartflag"] == 1 else "无控镖"
            self.table.setItem(row, 1, QTableWidgetItem(dart_type))
            self.table.setItem(row, 2, QTableWidgetItem(str(dart["yawoffset"])))
            self.table.setItem(row, 3, QTableWidgetItem(str(dart["pitchoffset"])))

    def set_order(self, idx):
        current_row = self.table.currentRow()
        if current_row == -1:
            QMessageBox.warning(self, "警告", "请先选择表格中的飞镖！")
            return
        selected_dart = self.dart_data[current_row]
        self.selected_darts[idx] = selected_dart
        self.update_selected_label()
        dart_type = "有控镖" if selected_dart["dartflag"] == 1 else "无控镖"
        QMessageBox.information(self, "设置成功", f"已将飞镖{selected_dart['id']}({dart_type})设为第{idx + 1}发")

    def update_selected_label(self):
        text = ""
        for i in range(4):
            dart = self.selected_darts[i]
            if dart:
                dart_type = "有控" if dart["dartflag"] == 1 else "无控"
                text += f"{i + 1}:(ID{dart['id']},{dart_type},y:{dart['yawoffset']},p:{dart['pitchoffset']})  "
            else:
                text += f"{i + 1}:无  "
        self.selected_label.setText(f"已选上场顺序：{text}")

    def clear_order(self):
        self.selected_darts = [None, None, None, None]
        self.update_selected_label()
        QMessageBox.information(self, "成功", "已清空所有上场顺序")

    def add_dart(self):
        dialog = DartEditDialog(self)
        if dialog.exec_():
            new_dart = dialog.get_dart_data()
            if not new_dart:
                return
            for dart in self.dart_data:
                if dart["id"] == new_dart["id"]:
                    QMessageBox.warning(self, "警告", "飞镖编号已存在！")
                    return
            self.dart_data.append(new_dart)
            if DartDataManager.save_data(self.dart_data):
                dart_type = "有控镖" if new_dart["dartflag"] == 1 else "无控镖"
                QMessageBox.information(self, "成功", f"新增{dart_type}成功！")
                self.update_table()

    def edit_dart(self):
        current_row = self.table.currentRow()
        if current_row == -1:
            QMessageBox.warning(self, "警告", "请先选择表格中的飞镖！")
            return
        dialog = DartEditDialog(self, self.dart_data[current_row])
        if dialog.exec_():
            edited_dart = dialog.get_dart_data()
            if not edited_dart:
                return
            for i, dart in enumerate(self.dart_data):
                if i != current_row and dart["id"] == edited_dart["id"]:
                    QMessageBox.warning(self, "警告", "飞镖编号已存在！")
                    return
            self.dart_data[current_row] = edited_dart
            for i in range(4):
                if self.selected_darts[i] and self.selected_darts[i]["id"] == edited_dart["id"]:
                    self.selected_darts[i] = edited_dart
            if DartDataManager.save_data(self.dart_data):
                dart_type = "有控镖" if edited_dart["dartflag"] == 1 else "无控镖"
                QMessageBox.information(self, "成功", f"编辑{dart_type}成功！")
                self.update_table()
                self.update_selected_label()

    def delete_dart(self):
        current_row = self.table.currentRow()
        if current_row == -1:
            QMessageBox.warning(self, "警告", "请先选择表格中的飞镖！")
            return
        del_dart = self.dart_data[current_row]
        if QMessageBox.question(self, "确认", f"确定删除飞镖ID{del_dart['id']}吗？",
                                QMessageBox.Yes | QMessageBox.No) == QMessageBox.Yes:
            for i in range(4):
                if self.selected_darts[i] and self.selected_darts[i]["id"] == del_dart["id"]:
                    self.selected_darts[i] = None
            del self.dart_data[current_row]
            if DartDataManager.save_data(self.dart_data):
                QMessageBox.information(self, "成功", "删除飞镖成功！")
                self.update_table()
                self.update_selected_label()

    # ----------------- 串口与视觉控制 -----------------
    def scan_serial_ports(self):
        import serial.tools.list_ports
        self.port_combo.clear()
        ports = list(serial.tools.list_ports.comports())
        if not ports:
            self.port_combo.addItem("未检测到串口设备", None)
            return
        for port in ports:
            self.port_combo.addItem(f"{port.device} - {port.description}", port.device)
        for i in range(self.port_combo.count()):
            if any(k in self.port_combo.itemText(i) for k in ["STM32", "USB Serial", "Virtual COM"]):
                self.port_combo.setCurrentIndex(i)
                break

    def connect_stm32(self):
        port = self.port_combo.currentData()
        if port is None:
            QMessageBox.warning(self, "警告", "请选择有效的串口端口！")
            return
        baudrate = int(self.serial_config.get("baudrate", 115200))
        self.serial_thread = SerialThread(port=port, baudrate=baudrate)
        # Qt信号直接更新日志（SerialThread内部也会通过ROS2话题发布，主节点订阅后同样触发update_log）
        self.serial_thread.status_signal.connect(self.update_log)
        self.serial_thread.recv_signal.connect(self.update_log)
        self.serial_thread.start()
        self.connect_btn.setEnabled(False)
        self.disconnect_btn.setEnabled(True)
        self.update_log(f"正在连接：{port}")

    def disconnect_stm32(self):
        if self.serial_thread:
            self.serial_thread.stop()
            self.serial_thread.wait()
            self.serial_thread = None
        self.connect_btn.setEnabled(True)
        self.disconnect_btn.setEnabled(False)
        self.update_log("串口已断开")

    # ----------------- 视觉/二维码操作 -----------------
    def start_vision(self):
        if self.vision_worker and self.vision_worker.isRunning():
            QMessageBox.information(self, "信息", "视觉已在运行")
            return
        camera_id = int(self.vision_config.get("camera_id", 0))
        zoom_factor = float(self.vision_config.get("zoom_factor", 1.0))
        self.vision_worker = VisionWorker(
            serial_thread=self.serial_thread,
            camera_id=camera_id,
            zoom_factor=zoom_factor,
            vision_config=self.vision_config,
        )
        self.vision_worker.frame_ready.connect(self.update_preview)
        self.vision_worker.record_status.connect(self.update_log)
        self.vision_worker.recording_state_changed.connect(self.on_recording_state_changed)
        self.vision_worker.start()
        self.start_vision_btn.setEnabled(False)
        self.stop_vision_btn.setEnabled(True)
        self.record_btn.setEnabled(True)
        self.record_btn.setText("开始录制")
        self._is_recording = False
        self.update_log("视觉已启动")

    def stop_vision(self):
        if not self.vision_worker:
            self.start_vision_btn.setEnabled(True)
            self.stop_vision_btn.setEnabled(False)
            return
        self.update_log("正在停止视觉，请稍候...")
        try:
            if self._is_recording:
                self.vision_worker.stop_recording()
            self.vision_worker.stop()
            self.vision_worker.wait(3000)
            if self.vision_worker.isRunning():
                self.update_log("视觉线程停止超时（仍在运行）")
            else:
                self.update_log("视觉已停止")
        except Exception as e:
            self.update_log(f"停止视觉出错: {e}")
        finally:
            try:
                self.vision_worker.frame_ready.disconnect(self.update_preview)
            except Exception:
                pass
            try:
                self.vision_worker.record_status.disconnect(self.update_log)
            except Exception:
                pass
            try:
                self.vision_worker.recording_state_changed.disconnect(self.on_recording_state_changed)
            except Exception:
                pass
            self.vision_worker = None
            self.preview_label.clear()
            self.preview_label.setText("视觉识别")
            self.start_vision_btn.setEnabled(True)
            self.stop_vision_btn.setEnabled(False)
            self.record_btn.setEnabled(False)
            self.record_btn.setText("开始录制")
            self._is_recording = False

    def toggle_recording(self):
        if not self.vision_worker or not self.vision_worker.isRunning():
            QMessageBox.warning(self, "警告", "请先启动视觉")
            return

        if self._is_recording:
            self.vision_worker.stop_recording()
            return

        if not self.vision_worker.start_recording():
            QMessageBox.warning(self, "警告", "开始录制失败，请检查相机状态")

    def on_recording_state_changed(self, recording):
        self._is_recording = bool(recording)
        self.record_btn.setText("停止录制" if self._is_recording else "开始录制")

    def update_preview(self, qimage):
        try:
            pix = QPixmap.fromImage(qimage)
            pix = pix.scaled(self.preview_label.size(), Qt.KeepAspectRatio, Qt.SmoothTransformation)
            self.preview_label.setPixmap(pix)
        except Exception:
            pass

    def on_scan_qr(self):
        if self.vision_worker and self.vision_worker.isRunning():
            self.vision_worker.pause()
            time.sleep(0.05)
        self.update_log("开始扫码，请对准二维码...")
        qr_camera_id = int(self.qrcode_config.get("camera_id", 0))
        qr_timeout = int(self.qrcode_config.get("timeout", 50))
        config = scan_qr_once(camera_id=qr_camera_id, timeout=qr_timeout)
        if config:
            self.transfer_area = config
            text = f"已扫码：{config['dart_count']} 支飞镖\n"
            for d in config['darts']:
                dart_type = "有控" if d.get('dartflag') == 1 else "无控"
                text += f"第{d.get('order')}发: ID{d.get('id')} ({dart_type}) Y:{d.get('yawoffset')} P:{d.get('pitchoffset')}\n"
            self.transfer_label.setText(text)
            self.update_log("扫码成功，已放入传递区")
        else:
            self.transfer_area = None
            self.transfer_label.setText("传递区：空 或 扫码失败")
            self.update_log("未识别到有效二维码")
        if self.vision_worker and self.vision_worker.isRunning():
            self.vision_worker.resume()

    def apply_transfer_to_selected(self):
        """直接将扫码获得的飞镖数据应用到发送区"""
        if not self.transfer_area:
            QMessageBox.warning(self, "警告", "传递区为空，请先扫码导入")
            return
        darts = self.transfer_area.get('darts', [])
        if not darts:
            QMessageBox.warning(self, "警告", "传递区没有飞镖数据")
            return
        self.selected_darts = [None, None, None, None]
        applied_count = 0
        for dart_config in darts:
            try:
                order = int(dart_config.get('order', 0))
                if not (1 <= order <= 4):
                    print(f"警告：无效的order值 {order}，跳过")
                    continue
                dart_data = {
                    'id': int(dart_config.get('id', 0)),
                    'dartflag': int(dart_config.get('dartflag', 0)),
                    'yawoffset': float(dart_config.get('yawoffset', 0.0)),
                    'pitchoffset': float(dart_config.get('pitchoffset', 0.0))
                }
                self.selected_darts[order - 1] = dart_data
                applied_count += 1
                print(f"应用飞镖到第{order}发: ID={dart_data['id']}, "
                      f"类型={'有控' if dart_data['dartflag'] == 1 else '无控'}")
            except (ValueError, TypeError, KeyError) as e:
                print(f"处理飞镖数据出错: {e}, 数据: {dart_config}")
                continue
        self.update_selected_label()
        if applied_count > 0:
            QMessageBox.information(self, "成功", f"已将 {applied_count} 个飞镖配置应用到发送区")
        else:
            QMessageBox.warning(self, "失败", "未能应用任何飞镖配置，请检查二维码数据格式")

    def send_order_to_STM32(self):
        if not self.serial_thread or not self.serial_thread.is_connected:
            QMessageBox.warning(self, "警告", "请先连接STM32")
            return
        if all(dart is None for dart in self.selected_darts):
            QMessageBox.warning(self, "警告", "请先设置上场顺序")
            return
        success_cnt = 0
        for i, dart in enumerate(self.selected_darts):
            if dart:
                order = i + 1
                if self.serial_thread.send_dart_data(
                        order, dart["id"], dart["dartflag"],
                        dart["yawoffset"], dart["pitchoffset"]):
                    success_cnt += 1
                    time.sleep(0.1)
                else:
                    QMessageBox.warning(self, "发送失败", f"第{order}发飞镖发送失败")
                    return
        if success_cnt > 0:
            QMessageBox.information(self, "成功", f"已经发送{success_cnt}个飞镖配置")
            self.update_log(f"已发送{success_cnt}个飞镖配置")
        else:
            QMessageBox.information(self, "信息", "无需要传输")

    def update_log(self, log):
        self.log_text.setText(str(log))

    def closeEvent(self, event):
        if self.vision_worker:
            try:
                self.vision_worker.stop()
                self.vision_worker.wait(2000)
            except Exception:
                pass
        if self.serial_thread:
            try:
                self.serial_thread.stop()
                self.serial_thread.wait()
            except Exception:
                pass
        # 关闭主ROS2节点
        try:
            ros_runtime.remove_node(self._main_node, destroy=True)
            ros_runtime.shutdown()
        except Exception:
            pass
        event.accept()
