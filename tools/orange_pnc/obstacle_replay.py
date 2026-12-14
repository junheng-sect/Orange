"""Exercise the deployed guard with the calibrated lag and wheel velocity model, without ROS."""

import argparse
import csv
from pathlib import Path
import subprocess
import sys

from threshold_header import LIMITS


def run(exe, model, case, path):
    drive = model.DriveResponse()
    encoder = model.WheelFeedback()
    x = v = 0.0
    positions = []
    min_gap = 100.0
    stopped = None
    last_scan = last_heartbeat = 0.0
    with subprocess.Popen([str(exe)], stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True) as p:
        for i in range(1250):
            t = i * 0.02
            actual, _ = drive.tick(t)
            x += actual * 0.02
            v, _ = encoder.update(t, x, 0, 0) or (0, 0)
            obs = 0.95 if case == "obstacle" and 2 <= t < 5 else -1
            # First request occurs before the clearance interval has elapsed.
            resume = int(i in (270, 400))
            scan = int(case != "scan_loss" or not 2 <= t < 4)
            heartbeat = int(case != "heartbeat_loss" or not 2 <= t < 4)
            if scan:
                last_scan = t
            if heartbeat:
                last_heartbeat = t
            p.stdin.write(f"{t} {x} {v} {obs} {resume} {scan} {heartbeat}\n")
            p.stdin.flush()
            cmd, held, latched, s, arrived = map(float, p.stdout.readline().split())
            drive.command(t, cmd, 0)
            positions.append([t, x, v, cmd, obs, held, latched, s, arrived])
            if t >= 2 and stopped is None and abs(v) < 0.01:
                stopped = t
            if obs > 0:
                min_gap = min(min_gap, obs - x - 0.43589)
            if case == "obstacle":
                if 2 <= t < 8:
                    assert held and not cmd
                if t >= 8:
                    assert not held
            elif case == "scan_loss":
                if (t - last_scan > LIMITS["car"]["scan_timeout_s"] or t >= 4) and t < 8:
                    assert held and not latched and not cmd
                if t >= 8:
                    assert not held
            elif t >= 2:
                expired = t >= 4 or t - last_heartbeat > LIMITS["navigation"]["command_timeout_s"]
                assert bool(latched) == expired
                if expired:
                    assert not cmd
            if arrived or (case == "heartbeat_loss" and t >= 9):
                break
        p.stdin.close()
        if p.wait():
            raise RuntimeError(case)
    if case == "obstacle":
        assert min_gap >= 0.10 and arrived and abs(x - 2) < 0.05 and stopped < 5
    elif case == "scan_loss":
        assert not latched and arrived and abs(x - 2) < 0.05 and stopped < 5
    else:
        assert latched and abs(v) < 0.01 and not arrived
    with (path / (case + ".csv")).open("w") as f:
        w = csv.writer(f)
        w.writerow("time x velocity command obstacle held latched progress arrived".split())
        w.writerows(positions)
    print(
        case,
        "first below 0.01 m/s",
        stopped,
        "s, final",
        round(x, 4),
        "m",
        "min conserv. gap " + str(round(min_gap, 4)) + " m" if case == "obstacle"
        else "fault latched" if latched else "resumed after explicit request",
    )


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--binary", type=Path, required=True)
    parser.add_argument("--sim", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    sys.path.insert(0, str(args.sim / "src/orange_sim_bringup"))
    import m65_response

    args.out.mkdir(parents=True, exist_ok=True)
    for name in ("obstacle", "scan_loss", "heartbeat_loss"):
        run(args.binary, m65_response, name, args.out)
