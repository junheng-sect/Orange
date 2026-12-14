"""Closed-loop test of the deployed C++ law against Orange-Sim's measured M65 drive model."""

import argparse
import collections
import csv
import json
import math
from pathlib import Path
import subprocess
import sys

import numpy as np

ROOT = Path(__file__).resolve().parents[2]


def routes(outputs):
    pq = json.loads((ROOT / "src/navigation/car_motion/config/tether_test6.json").read_text())
    p = np.array(pq["points"])
    ac = next(
        (outputs / "2026-12-12").glob(
            "M65_155840*/raw/src/navigation/car_motion/config/tether_test6_ac_grid.json"
        )
    )
    s = next((outputs / "2026-12-07").glob("M65_222607*/fixed_s_route.json"))
    return {
        "straight": np.array([[i / 40, 0.0, 0.0] for i in range(41)]),
        "S": np.array(json.loads(s.read_text())),
        "PBCQ": p[:70],
        "QDAP": p[69:],
        "ABC": np.array(json.loads(ac.read_text())["points"][:72]),
    }


def closed_loop(proc, drive, route, offset, angle, delay, seed):
    motor, fb = drive.DriveResponse(), drive.WheelFeedback()
    rng = np.random.default_rng(seed)
    start = route[0]
    x, y, yaw = start + [-offset * math.sin(start[2]), offset * math.cos(start[2]), math.radians(angle)]
    history = collections.deque(maxlen=delay + 1)
    proc.stdin.write(str(len(route)) + "\n")
    for a, b, c in route:
        proc.stdin.write(f"{a} {b} {c} 0.15 0.40\n")
    trace = []
    raw = (0.0, 0.0)
    for i in range(2500):
        t = i * 0.02
        v, w = motor.tick(t)
        x += v * math.cos(yaw + w * 0.01) * 0.02
        y += v * math.sin(yaw + w * 0.01) * 0.02
        yaw += w * 0.02
        raw = fb.update(t, x, y, yaw) or raw
        if i % 3 == 0:  # 16.7 Hz position, encoder's delayed velocity feedback
            noise = rng.normal(0, [0.002, 0.002, 0.004]) if delay else np.zeros(3)
            measured = np.array([x, y, yaw]) + noise
        history.append(measured)
        proc.stdin.write(" ".join(map(str, [t, *history[0], *raw])) + "\n")
        proc.stdin.flush()
        resp = proc.stdout.readline().split()
        cv, cw, s, cross, phase = map(float, resp[:5])
        if abs(cv) > 0.150001 or abs(cw) > 0.400001 or cv < 0:
            raise AssertionError("speed bound")
        motor.command(t, cv, cw)
        trace.append([t, x, y, yaw, s, cross, cv, cw, v, w, phase])
        if phase >= 4:
            break
    proc.stdin.write("-1\n")
    end = route[-1]
    track = np.array(trace)
    return dict(
        success=phase == 4,
        reason=" ".join(resp[5:]),
        duration_s=t,
        p95_cm=np.percentile(track[:, 5], 95) * 100,
        max_cm=max(track[:, 5]) * 100,
        parked_cm=math.hypot(x - end[0], y - end[1]) * 100,
        heading_deg=abs(math.degrees(math.remainder(yaw - end[2], 2 * math.pi))),
    ), trace


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--sim", required=True, type=Path)
    parser.add_argument("--outputs", type=Path)
    parser.add_argument("--scan-transfer", action="store_true", help="只回放 test7 固定转场，记录到站精度")
    parser.add_argument("--binary", required=True)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    sys.path.insert(0, str(args.sim / "src/orange_sim_bringup"))
    import m65_response

    args.out.mkdir(parents=True, exist_ok=True)
    results = []
    cmd = [args.binary]
    cases = [(0, 0, 0), (0, 0, 2), (0.03, 2, 3), (-0.03, -2, 3), (0.035, -4, 4), (-0.035, 4, 4)]
    if args.scan_transfer:
        cmd.append("--scan-transfer")
        cfg = json.loads((ROOT / "src/navigation/car_motion/config/tether_test7.json").read_text())
        paths = {"P1P2": np.array(cfg["points"])}
        cases += [(.06283, 0, 0), (-.063, 6, 2), (0, -6, 3)]
    else:
        if args.outputs is None:
            parser.error("--outputs is required unless --scan-transfer is set")
        paths = routes(args.outputs)
    with subprocess.Popen(cmd, stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True) as p:
        for name, path in paths.items():
            for offset, angle, delay in cases:
                row, trace = closed_loop(p, m65_response, path, offset, angle, delay, len(results))
                row.update(route=name, start_cross_m=offset, start_yaw_deg=angle, delay_s=delay * 0.02)
                results.append(row)
                if not delay or not row["success"]:
                    print(name, row)
                with (args.out / f"{len(results):02d}_{name}.csv").open("w") as f:
                    w = csv.writer(f)
                    w.writerow("seconds x y yaw s distance cmd_v cmd_w v w phase".split())
                    w.writerows(trace)
        p.stdin.close()
        if p.wait():
            raise RuntimeError("controller crashed")
    with (args.out / "simulation.json").open("w") as f:
        json.dump(results, f, indent=2)
    print("passed", sum(r["success"] for r in results), "/", len(results))
    for k in ["p95_cm", "max_cm", "parked_cm", "heading_deg"]:
        print("worst", k, max(r[k] for r in results))
    if not all(
        r["success"] and r["max_cm"] <= 10
        and (args.scan_transfer or (r["parked_cm"] <= 5 and r["heading_deg"] <= 5))
        for r in results
    ):
        sys.exit(1)


if __name__ == "__main__":
    main()
