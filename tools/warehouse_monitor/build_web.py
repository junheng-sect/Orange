"""Assemble the same ugv controls in both consoles, then bundle the desktop scripts."""
from pathlib import Path
import subprocess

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


def replay_page():
    # Keep navigation in sync without importing any device scripts into replay.
    console = (ROOT / "console.html").read_text()
    nav = console[console.index("<h1>"):console.index("</nav>") + 6]
    nav = nav.replace(" data-route", "").replace('href="/replay"', 'href="/replay" aria-current="page"')
    return (ROOT / "replay.html").read_text().replace("<!-- nav -->", nav)


def bundle(entry):
    subprocess.run(["./node_modules/.bin/esbuild", entry, "--bundle", "--format=iife",
                    "--minify", "--target=es2020", "--supported:template-literal=false",
                    f"--outfile=web/{entry}"], check=True, cwd=ROOT)


if __name__ == "__main__":
    bundle("monitor.js")
    bundle("replay.js")
    (ROOT / "web/index.html").write_text(page())
    (ROOT / "web/replay.html").write_text(replay_page())
