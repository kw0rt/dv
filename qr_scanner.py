import time
import cv2
import json
from pyzbar import pyzbar

def scan_qr_once(camera_id=0, timeout=20):
    """
    打开摄像头扫描二维码（阻塞，直到识别到或超时）。
    返回识别到的配置 dict 或 None。
    QR 内容应为包含 'dart_configs' 的 JSON（与 qrcode.py 相同格式）。
    """
    cap = cv2.VideoCapture(camera_id)
    if not cap.isOpened():
        print("QR：无法打开摄像头")
        return None

    start = time.time()
    found = None
    try:
        while time.time() - start < timeout and found is None:
            ret, frame = cap.read()
            if not ret:
                time.sleep(0.01)
                continue

            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            barcodes = pyzbar.decode(gray)
            for barcode in barcodes:
                data = barcode.data.decode('utf-8')
                try:
                    j = json.loads(data)
                    if isinstance(j, dict) and 'dart_configs' in j:
                        found = {
                            'raw_data': j,
                            'darts': j.get('dart_configs', []),
                            'dart_count': len(j.get('dart_configs', [])),
                            'version': j.get('version', '未知'),
                            'timestamp': j.get('timestamp', '')
                        }
                        break
                except json.JSONDecodeError:
                    continue

            cv2.imshow("QR Scanner (press q to cancel)", frame)
            if cv2.waitKey(1) & 0xFF == ord('q'):
                break
    finally:
        cap.release()
        cv2.destroyWindow("QR Scanner (press q to cancel)")

    return found