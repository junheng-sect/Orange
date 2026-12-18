"""桌面与任务共享场地加载器。"""
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[2]
if 'map_manager' not in sys.modules:
    sys.path.append(str(ROOT/'src/localization/map_manager/src'))
from map_manager.site import load_site


def load_track(workspace, task_id):
    if task_id != "tether_test7":
        raise ValueError("未知车机路线")
    return load_site(root=Path(workspace)).route()[1]
