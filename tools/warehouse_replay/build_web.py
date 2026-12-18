"""只构建独立回放脚本，页面和样式直接从 web/ 提供。"""
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT.parents[1]))
from tools.warehouse_common.bundle import bundle


if __name__ == "__main__":
    bundle(ROOT / "replay.js")
