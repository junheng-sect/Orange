"""Foreground child of the board's base. No shell arguments from the browser."""
import os
import sys

from console_protocol import ROOT, TASKS, ROOF, FOUR_TASKS, ROUNDTRIP

sys.path[:0] = [str(ROOT/"tools/uav/missions"), str(ROOT/"tools/uav"), str(ROOT)]


def main(task):
    if task in FOUR_TASKS:
        from mission_mn_four import main as run
    elif task == ROUNDTRIP:
        from mission_mn_roundtrip import main as run
    elif task == ROOF:
        from mission_mn_follow import main as run
    elif task == "uav_test7":
        from mission_test7 import main as run
    else:
        raise ValueError("未知自动任务")
    sys.argv = [TASKS[task][-1]]
    if task in FOUR_TASKS:
        run(task)
    else:
        run()


if __name__ == "__main__":
    main(sys.argv[1])
