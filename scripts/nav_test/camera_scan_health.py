"""保留旧 scanner 的 camera_scan_health 导入路径。"""
from pathlib import Path
import sys

root = str(Path(__file__).resolve().parents[2])
if root not in sys.path:
    sys.path.insert(0, root)
from tools.uav.camera_scan_health import (
    CAMERA_FRAME, CORNERS, FULL_INFO, FULL_SIZE, SERVICES, SMALL_INFO, SMALL_SIZE,
    CameraScanTelemetry, fresh_message, valid_camera_info,
)
