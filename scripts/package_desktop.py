#!/usr/bin/env python3
"""按各自的运行清单生成桌面发布目录。保留仓库相对路径，不携带机器配置。"""
import argparse
from pathlib import Path
from shutil import copy2

ROOT = Path(__file__).resolve().parents[1]


def files(directory, names):
    return [Path(directory) / name for name in names.split()]


VIEW = files("tools/warehouse_common", """
    __init__.py map_cloud.py viewer_walls.py mixed_map_rooms.json wall_profiles.json
    view.css THREE-LICENSE.txt
""")
GATES = files("src/navigation/orange_gates", "package.xml src/orange_gates/__init__.py") + [
    Path("config/thresholds.yaml")]
LEGACY = files("scripts/flight_archive", "__init__.py legacy.py")

# 明确列出随包文件，避免收进 .env、设备端点、开发工具或其他网页程序。
RELEASES = {
    "monitor": VIEW + files("tools/warehouse_monitor", """
        warehouse-monitor desktop.py check_desktop.py README.md requirements.txt tasks.json
        archive_service.py board_connection.py camera_view.py console_dispatch.py console_protocol.py
        inspection.py scan_connection.py scan_records.py tether_config.py tether_tracks.py
        build_web.py console.html scene.html stack.html
        web/index.html web/monitor.js web/monitor.css web/console.css web/scene.css web/stack.css
        web/log_pages.css web/winch.js web/archive.html web/archive.js web/archive.css
    """) + files("tools/ugv_web", "index.html app.js maps.js rosbridge.js style.css")
    + files("scripts/flight_archive", """
        __init__.py batch.py board_scan.py legacy.py pairing.py px4_reader.py remote.py storage.py
    """) + files("src/localization/map_manager/src/map_manager", "__init__.py calib.py site.py validator.py")
    + files("src/localization/uav_relocalization/config", "indoor.yaml outdoor.yaml")
    + files("config", """
        sites/indoor_fly.yaml sites/outdoor.yaml routes/indoor_fly/scan.yaml
        routes/indoor_fly/test7.json routes/indoor_fly/ugv_grid.json
    """),
    "replay": VIEW + GATES + LEGACY + files("tools/warehouse_replay", """
        warehouse-replay README.md requirements.txt replay_server.py replay_service.py
        replay_archive.py replay_bag.py web/index.html web/replay.js web/replay.css
    """) + files("src/localization/uav_relocalization/src/uav_relocalization", """
        __init__.py cache.py settings.py
    """),
    "review": GATES + LEGACY + files("tools/bag_review", """
        bag-review README.md requirements.txt __init__.py analysis.py archive.py cache.py control.py
        coverage.py degeneracy.py faults.py flight.py model.py sections.py server.py step_response.py
        tether.py ulog.py worker.py examples/tether_tension.yaml extensions/__init__.py
        extensions/tether_angle.py static/app.js static/charts.js static/index.html static/style.css
    """) + files("tools", "lio_degeneracy_analysis.py")
    + files("src/navigation/orange_gates/src/orange_gates", "events.py legacy.py policy.py")
    + files("scripts/flight_archive", "pairing.py")
    + files("scripts/rc_record", """
        recording_registry.py profiles/base.yaml profiles/builtins.yaml profiles/tether_angle.yaml
    """),
}


def package(name, destination):
    for path in RELEASES[name]:
        source = ROOT / path
        if not source.is_file() or source.resolve() != source:
            raise ValueError(f"发布文件缺失或路径不是普通文件 · {path}")
    destination.mkdir(parents=True, exist_ok=False)
    for path in RELEASES[name]:
        target = destination / path
        target.parent.mkdir(parents=True, exist_ok=True)
        copy2(ROOT / path, target)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("tool", choices=RELEASES)
    parser.add_argument("destination", type=Path, help="尚不存在的发布目录")
    args = parser.parse_args()
    try:
        package(args.tool, args.destination)
    except (OSError, ValueError) as error:
        parser.exit(1, f"打包失败 · {error}\n")
    print(f"{args.tool} · {len(RELEASES[args.tool])} 个文件 · {args.destination}")
