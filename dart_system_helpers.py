import json
from PyQt5.QtWidgets import QDialog, QFormLayout, QMessageBox, QHBoxLayout, QPushButton, QVBoxLayout, QSpinBox, QComboBox
from PyQt5.QtGui import QFont

class DartDataManager:
    FILE_PATH = "dart_data.json"

    @staticmethod
    def load_data():
        try:
            with open(DartDataManager.FILE_PATH, "r", encoding="utf-8") as f:
                data = json.load(f)
                for item in data:
                    if "dartflag" not in item:
                        item["dartflag"] = 0
                    if "yawoffset" not in item:
                        item["yawoffset"] = 0
                    if "pitchoffset" not in item:
                        item["pitchoffset"] = 0
                return data
        except (FileNotFoundError, json.JSONDecodeError):
            return [
                {"id": 1, "dartflag": 0, "yawoffset": 2, "pitchoffset": 1},
                {"id": 2, "dartflag": 0, "yawoffset": 1, "pitchoffset": 0},
                {"id": 3, "dartflag": 1, "yawoffset": 0, "pitchoffset": 0},
                {"id": 4, "dartflag": 0, "yawoffset": 1, "pitchoffset": 1}
            ]

    @staticmethod
    def save_data(data):
        try:
            with open(DartDataManager.FILE_PATH, "w", encoding="utf-8") as f:
                json.dump(data, f, ensure_ascii=False, indent=2)
            return True
        except Exception as e:
            print(f"保存失败：{e}")
            return False

class DartEditDialog(QDialog):
    def __init__(self, parent=None, dart_data=None):
        super().__init__(parent)
        self.setWindowTitle("编辑飞镖信息" if dart_data else "新增飞镖信息")
        self.setFixedSize(1000, 500)
        self.dart_data = dart_data if dart_data else {}
        self.init_ui()

    def init_ui(self):
        layout = QFormLayout()
        self.setFont(QFont("微软雅黑", 15))

        self.id_edit = QSpinBox()
        self.id_edit.setRange(1, 99)
        self.id_edit.setFixedHeight(120)
        self.id_edit.setValue(self.dart_data.get("id", 1))
        self.id_edit.setStyleSheet("""
            QSpinBox {
                font-size: 40px;  /* 只增大数字字体 */
            }
            QSpinBox::up-button, QSpinBox::down-button {
                width: 50px;  /* 增大按钮宽度 */
                height: 60px; /* 增大按钮高度 */
            }
        """)

        self.dartflag_combo = QComboBox()
        self.dartflag_combo.addItem("无控镖 (dartflag=0)", 0)
        self.dartflag_combo.addItem("有控镖 (dartflag=1)", 1)
        current_flag = self.dart_data.get("dartflag", 0)
        index = self.dartflag_combo.findData(current_flag)
        if index >= 0:
            self.dartflag_combo.setCurrentIndex(index)
        self.dartflag_combo.currentIndexChanged.connect(self.on_dartflag_changed)

        self.yawoffset_edit = QSpinBox()
        self.yawoffset_edit.setRange(-100, 100)
        self.yawoffset_edit.setFixedHeight(120)
        self.yawoffset_edit.setValue(self.dart_data.get("yawoffset", 0))
        self.yawoffset_edit.setStyleSheet("""
            QSpinBox {
                font-size: 40px;  /* 只增大数字字体 */
            }
            QSpinBox::up-button, QSpinBox::down-button {
                width: 50px;
                height: 60px;
            }
        """)

        self.pitchoffset_edit = QSpinBox()
        self.pitchoffset_edit.setRange(-100, 100)
        self.pitchoffset_edit.setFixedHeight(120)
        self.pitchoffset_edit.setValue(self.dart_data.get("pitchoffset", 0))
        self.pitchoffset_edit.setStyleSheet("""
            QSpinBox {
                font-size: 40px;  /* 只增大数字字体 */
            }
            QSpinBox::up-button, QSpinBox::down-button {
                width: 50px;
                height: 60px;
            }
        """)

        self.on_dartflag_changed()

        layout.addRow("飞镖编号：", self.id_edit)
        layout.addRow("镖类型：", self.dartflag_combo)
        layout.addRow("yawoffset：", self.yawoffset_edit)
        layout.addRow("pitchoffset：", self.pitchoffset_edit)

        btn_layout = QHBoxLayout()
        self.ok_btn = QPushButton("确认")
        self.cancel_btn = QPushButton("取消")
        self.ok_btn.clicked.connect(self.accept)
        self.cancel_btn.clicked.connect(self.reject)
        btn_layout.addWidget(self.ok_btn)
        btn_layout.addWidget(self.cancel_btn)

        main_layout = QVBoxLayout()
        main_layout.addLayout(layout)
        main_layout.addLayout(btn_layout)
        self.setLayout(main_layout)

    def on_dartflag_changed(self):
        # dartflag = self.dartflag_combo.currentData()
        # if dartflag == 1:
        #     self.yawoffset_edit.setEnabled(False)
        #     self.pitchoffset_edit.setEnabled(False)
        #     self.yawoffset_edit.setValue(0)
        #     self.pitchoffset_edit.setValue(0)
        # else:
        #     self.yawoffset_edit.setEnabled(True)
        #     self.pitchoffset_edit.setEnabled(True)
        pass

    def get_dart_data(self):
        try:
            dartflag = self.dartflag_combo.currentData()
            yawoffset = self.yawoffset_edit.value()
            pitchoffset = self.pitchoffset_edit.value()
            return {
                "id": self.id_edit.value(),
                "dartflag": dartflag,
                "yawoffset": yawoffset,
                "pitchoffset": pitchoffset
            }
        except:
            QMessageBox.warning(self, "警告", "请输入有效的数字！")
            return None