import json
import os


DEFAULT_CONFIG = {
    "ui": {
        "window": {
            "title": "飞镖信息管理与STM32通信系统",
            "size": [900, 500],
            "font_family": "微软雅黑",
            "font_size": 2,
        },
        "preview": {
            "size": [500, 150],
        },
        "message_box": {
            "width": 400,
            "height": 200,
            "label_min_height": 100,
            "font_size": 16,
            "button_font_size": 14,
            "button_min_width": 120,
            "button_min_height": 50,
            "button_padding": 10,
        },
    },
    "serial": {
        "baudrate": 115200,
    },
    "vision": {
        "camera_id": 0,
        "zoom_factor": 1.0,
        "record_fps": 20.0,
        "hik": {
            "exposure_time": 16000,
            "gain": 13.0,
            "pixel_format": 35127316,
        },
        "lab_threshold": {
            "lower": [23, 0, 121],
            "upper": [255, 88, 255],
        },
    },
    "qrcode": {
        "camera_id": 0,
        "timeout": 50,
    },
}


def _deep_merge(base, override):
    if not isinstance(base, dict) or not isinstance(override, dict):
        return override

    merged = dict(base)
    for key, value in override.items():
        if key in merged and isinstance(merged[key], dict) and isinstance(value, dict):
            merged[key] = _deep_merge(merged[key], value)
        else:
            merged[key] = value
    return merged


def load_config(config_path="system_config.json"):
    cfg = DEFAULT_CONFIG

    if os.path.exists(config_path):
        try:
            with open(config_path, "r", encoding="utf-8") as f:
                user_cfg = json.load(f)
            if isinstance(user_cfg, dict):
                cfg = _deep_merge(DEFAULT_CONFIG, user_cfg)
        except Exception:
            cfg = DEFAULT_CONFIG
    else:
        try:
            with open(config_path, "w", encoding="utf-8") as f:
                json.dump(DEFAULT_CONFIG, f, ensure_ascii=False, indent=2)
        except Exception:
            pass

    return cfg
