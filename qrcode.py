"""
极简四发飞镖配置识别器
功能：只识别四发飞镖配置，识别到后自动停止并保存配置
"""

import cv2
import json
from pyzbar import pyzbar

class SimpleFourDartScanner:
    def __init__(self):
        self.camera_id = 0
        self.config_array = []  # 保存识别到的配置数组

    def start_scanning(self):
        """
        开始扫描，只识别四发飞镖配置
        识别到后自动停止并保存到数组
        """
        print("状态：等待识别四发飞镖配置...")
        print("识别到后自动停止")

        cap = cv2.VideoCapture(self.camera_id)
        if not cap.isOpened():
            print("摄像头打开失败")
            return

        found = False

        try:
            while not found:
                ret, frame = cap.read()
                if not ret:
                    break

                # 识别二维码
                config = self._scan_frame(frame)

                if config:
                    # 检查是否是四发飞镖
                    if config['dart_count'] == 4:
                        found = True
                        self._save_to_array(config)
                        self._print_config(config)

                # 显示简单画面
                cv2.imshow('四发飞镖识别', frame)

                # 按q退出
                if cv2.waitKey(1) & 0xFF == ord('q'):
                    print("用户退出")
                    break

        finally:
            cap.release()
            cv2.destroyAllWindows()

        if not found:
            print("未识别到四发飞镖配置")

    def _scan_frame(self, frame):
        """扫描单帧，返回飞镖配置"""
        try:
            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            barcodes = pyzbar.decode(gray)

            for barcode in barcodes:
                data = barcode.data.decode('utf-8')

                try:
                    json_data = json.loads(data)

                    # 检查是否是飞镖配置
                    if isinstance(json_data, dict) and 'dart_configs' in json_data:
                        darts = json_data.get('dart_configs', [])
                        dart_count = len(darts)

                        config = {
                            'raw_data': json_data,
                            'dart_count': dart_count,
                            'darts': darts,
                            'version': json_data.get('version', '未知'),
                            'timestamp': json_data.get('timestamp', '')
                        }

                        return config

                except json.JSONDecodeError:
                    continue

        except Exception as e:
            pass

        return None

    def _save_to_array(self, config):
        """
        保存配置到数组
        新的配置会覆盖旧的（只保留最新的）
        """
        # 清空数组，只保存最新的配置
        self.config_array = [config]
        print(f"配置已保存到数组（当前数组长度：{len(self.config_array)}）")

    def _print_config(self, config):
        """打印配置信息"""
        print("\n" + "=" * 40)
        print("识别到四发飞镖配置！")
        print("=" * 40)

        darts = config['darts']

        for dart in darts:
            dart_type = "有控镖" if dart.get('dartflag') == 1 else "无控镖"

            if dart_type == "无控镖":
                print(f"第{dart['order']}发：{dart_type} | "
                      f"ID:{dart['id']} | "
                      f"Yaw:{dart['yawoffset']}° | "
                      f"Pitch:{dart['pitchoffset']}°")
            else:
                print(f"第{dart['order']}发：{dart_type} | ID:{dart['id']}")

        print("=" * 40)

    def get_config_array(self):
        """获取配置数组"""
        return self.config_array

# 立即运行
if __name__ == "__main__":
    scanner = SimpleFourDartScanner()
    scanner.start_scanning()

    # 获取保存的配置
    configs = scanner.get_config_array()
    if configs:
        print(f"\n已保存 {len(configs)} 个配置")