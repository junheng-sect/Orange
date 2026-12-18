"""Assemble the same ugv controls in both consoles, then bundle the desktop scripts."""
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parent


def page():
    ugv_page = (ROOT.parent / "ugv_web/index.html").read_text()
    ugv = ugv_page.split("<!-- UGV_BEGIN -->", 1)[1].split("<!-- UGV_END -->", 1)[0]
    content = (ROOT / "console.html").read_text()
    for section, source in {"scene": (ROOT / "scene.html").read_text(),
                            "stack": (ROOT / "stack.html").read_text(),
                            "ugv": ugv}.items():
        content = content.replace(f"<!-- {section} -->", source.strip())
    return content


if __name__ == "__main__":
    sys.path.insert(0, str(ROOT.parents[1]))
    from tools.warehouse_common.bundle import bundle

    bundle(ROOT / "monitor.js")
    (ROOT / "web/index.html").write_text(page())
