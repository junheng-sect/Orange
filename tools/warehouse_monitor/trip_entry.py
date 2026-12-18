"""Foreground child of the board's base. No shell arguments from the browser."""
import os
import sys

from console_protocol import ROOT, TASKS

sys.path[:0] = [str(ROOT/"tools/uav/missions"), str(ROOT/"tools/uav"), str(ROOT)]


def main(task):
    from mission_test7 import main as run
    if task != "uav_test7":
        raise ValueError("未知自动任务")
    sys.argv = [TASKS[task][-1]]
    run()


if __name__ == "__main__":
    main(sys.argv[1])
