import sys

from PyQt5.QtWidgets import QApplication
from PyQt5.QtGui import QPalette, QColor

from dart_main_window import DartMainWindow
from system_config import load_config


def main():
    config = load_config()
    msg_cfg = config.get("ui", {}).get("message_box", {})

    app = QApplication(sys.argv)
    app.setStyle("Fusion")
    app.setStyleSheet(
        f"""
        QMessageBox {{
            min-width: {int(msg_cfg.get('width', 400))}px;
            min-height: {int(msg_cfg.get('height', 200))}px;
            font-size: {int(msg_cfg.get('font_size', 16))}px;
        }}
        QMessageBox QLabel {{
            font-size: {int(msg_cfg.get('font_size', 16))}px;
            min-height: {int(msg_cfg.get('label_min_height', 100))}px;
        }}
        QMessageBox QPushButton {{
            font-size: {int(msg_cfg.get('button_font_size', 14))}px;
            min-width: {int(msg_cfg.get('button_min_width', 120))}px;
            min-height: {int(msg_cfg.get('button_min_height', 50))}px;
            padding: {int(msg_cfg.get('button_padding', 10))}px;
        }}
    """
    )

    palette = QPalette()
    palette.setColor(QPalette.Window, QColor(240, 240, 240))
    palette.setColor(QPalette.Button, QColor(255, 255, 255))
    app.setPalette(palette)

    window = DartMainWindow(config=config)
    window.show()
    return app.exec_()


if __name__ == "__main__":
    sys.exit(main())
