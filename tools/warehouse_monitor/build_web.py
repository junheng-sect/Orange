"""Assemble the same car controls in both consoles, then bundle the desktop scripts."""
from pathlib import Path
import re
import subprocess

ROOT = Path(__file__).resolve().parent


def page():
    car_page = (ROOT.parent / "car_web/index.html").read_text()
    car = car_page.split("<!-- CAR_BEGIN -->", 1)[1].split("<!-- CAR_END -->", 1)[0]
    winch = re.search(r'<section [^>]*id="winch-panel".*?</section>', car_page, re.S)
    if not winch:
        raise ValueError("缺少绕线器面板")
    content = (ROOT / "console.html").read_text()
    for section, source in {"scene": (ROOT / "scene.html").read_text(),
                            "stack": (ROOT / "stack.html").read_text(),
                            "car": car, "winch": winch.group()}.items():
        content = content.replace(f"<!-- {section} -->", source.strip())
    return content


if __name__ == "__main__":
    html = page()
    subprocess.run(["./node_modules/.bin/esbuild", "monitor.js", "--bundle", "--format=iife",
                    "--minify", "--target=es2020", "--supported:template-literal=false",
                    "--outfile=web/monitor.js"], check=True, cwd=ROOT)
    (ROOT / "web/index.html").write_text(html)
