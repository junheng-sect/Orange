#!/usr/bin/env python3
"""检查空地控制台本机部署。只读取资源和配置，不启动服务或连接设备。"""
from contextlib import redirect_stderr, redirect_stdout
from importlib import import_module
import io
import json
import os
from pathlib import Path
import shutil
import sys

ROOT = Path(__file__).resolve().parent
GST_ELEMENTS = ("appsrc", "h264parse", "avdec_h264", "videoconvert", "appsink")


def check_entry():
    import desktop
    return callable(desktop.main) and os.access(ROOT / "warehouse-monitor", os.X_OK)


def check_assets():
    import build_web
    import desktop

    # 直接检查发布的文件。用户不需要 Git 元数据、Node.js 或本机打包工具。
    web = ROOT / "web"
    files = {web / name for name, _ in desktop.STATIC.values()}
    files.update(ROOT.parent / "car_web" / name for name in desktop.CAR_ASSETS.values())
    for path in files:
        data = path.read_bytes().strip()
        if not data or data.startswith(b"version https://git-lfs.github.com/"):
            return False
    return ((web / "index.html").read_text() == build_web.page()
            and (web / "replay.html").read_text() == build_web.replay_page()
            and b"mountCar" in (web / "monitor.js").read_bytes())


def check_catalog():
    import desktop
    import tether_config

    for name in ("mixed_map_rooms.json", "wall_profiles.json"):
        json.loads((ROOT / name).read_text())
    tether_config.load_site_calibrations(ROOT.parents[1])
    return bool(desktop.catalog(ROOT)["tasks"])


def check_config():
    import board_connection
    import tether_config

    repo = ROOT.parents[1]
    car = ROOT.parent / "car_web"
    board = board_connection.settings(repo / ".env")
    ssh_host = board["ORANGE_SSH_HOST"].strip()
    if not ssh_host or ssh_host.startswith("-") or not board["ORANGE_REMOTE_ROOT"].strip():
        return False
    # TetherConfig 会初始化本机 broker 目录，自检仅调用其纯配置读取函数。
    urls = tether_config.resolve_car_ws_urls(None, repo)
    host, port = tether_config.resolve_winch_config(None, None, car)
    return bool(urls and host and host.strip() and port)


def check_opencv():
    import cv2
    import numpy as np
    from camera_view import LocalDetector

    frame = np.full((128, 128, 3), 255, dtype=np.uint8)
    LocalDetector().boxes(frame)  # 与相机使用相同的 tag36h11 和 QR 接口。
    return cv2.imencode(".jpg", frame)[0]


def gstreamer():
    import gi
    gi.require_version("Gst", "1.0")
    from gi.repository import Gst
    Gst.init(None)
    return Gst


def main():
    passed = True

    def check(label, probe):
        nonlocal passed
        # 解析异常和库自身的诊断可能包含设备地址、凭据或完整配置行。
        try:
            with redirect_stderr(io.StringIO()), redirect_stdout(io.StringIO()):
                result = probe()
        except Exception:
            result = None
        print(("通过" if result else "失败") + "  " + label)
        passed = passed and bool(result)
        return result

    check("Python 3.11+", lambda: sys.version_info >= (3, 11))
    check("NumPy", lambda: import_module("numpy"))
    check("PyYAML", lambda: import_module("yaml"))
    check("ROS1 录包回放", lambda: import_module("rosbags.highlevel") and import_module("replay_bag"))
    check("SSH 客户端", lambda: shutil.which("ssh"))
    if check("桌面入口及依赖", check_entry):
        check("已构建的网页与小车资源", check_assets)
        check("任务目录、墙面与地图标定", check_catalog)
        check("板端、小车与绕线器配置解析（允许使用默认值）", check_config)
    check("OpenCV 的 ArUco、QR 与 JPEG", check_opencv)
    gst = check("PyGObject 与 GStreamer 1.0", gstreamer)
    if gst:
        for name in GST_ELEMENTS:
            check("GStreamer " + name, lambda name=name: gst.ElementFactory.make(name, None) is not None)
    print("仅检查本机部署，未验证设备地址、SSH 登录或实机状态。")
    return 0 if passed else 1


if __name__ == "__main__":
    sys.dont_write_bytecode = True
    sys.exit(main())
