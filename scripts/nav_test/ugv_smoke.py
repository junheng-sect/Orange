#!/usr/bin/env python3
"""M65 空车测试，单次执行。目标使用小车 map 坐标，yaw 为弧度。"""
import argparse
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from tools.ugv.ugv_client import UGVClient

ROUTES = Path(__file__).resolve().parents[2] / "config"


def run(client, args):
    if args.stop:
        client.stop()
        return
    legs = []
    if args.goal:
        goal = args.goal
    else:
        file = "tether_test7.json" if args.test7 else "tether_test6.json"
        route = json.loads((ROUTES / file).read_text())
        points = route["points"]
        goal = points[0]
        if args.test7:
            legs = [("P1 → P2", points)]
        else:
            q = route["breaks"][route["labels"].index("Q")]
            legs = [("P → Q", points[:q+1]), ("Q → P", points[q:])]
    if client.loc_score is not None:
        note = "（偏低，请确认已重定位）" if client.loc_score < 0.6 else ""
        print(f"定位匹配度 {client.loc_score:.2f}{note}", flush=True)
    print("前往", goal, flush=True)
    client.send_goal(*goal)
    for label, path in legs:
        if not client.wait_arrived():
            return False
        print("ARRIVED，执行", label, flush=True)
        client.send_path(path)
    if not client.wait_arrived():
        return False
    print("ARRIVED")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    group = parser.add_mutually_exclusive_group(required=True)
    group.add_argument("--goal", nargs=3, type=float, metavar=("X", "Y", "YAW"))
    group.add_argument("--test7", action="store_true")
    group.add_argument("--test6", action="store_true")
    group.add_argument("--stop", action="store_true")
    args = parser.parse_args()
    with UGVClient() as client:
        if run(client, args) is False:
            raise SystemExit("WebSocket 已断开，未确认到站")


if __name__ == "__main__":
    main()
