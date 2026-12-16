"""Foreground child of the board's base. No shell arguments from the browser."""
import os
import sys

from console_protocol import ROOT, TASKS

sys.path[:0] = [str(ROOT/"tools/uav/missions"), str(ROOT/"tools/uav"), str(ROOT)]


def main(task):
    import importlib
    import rospy
    from std_msgs.msg import String
    from tools.uav.missions import base_session as base

    script = TASKS[task][-1]
    mission = importlib.import_module(script)
    sys.argv = [script]
    if task != "uav_test5":
        mission.main()
        return

    rospy.init_node("test5_session", disable_signals=True)
    mode = rospy.Publisher("/winch/mode", String, queue_size=1)
    parent = os.getppid()

    def check():
        if parent != os.getppid():
            raise InterruptedError("底座会话已退出")

    mission.run_test5(base.mapping, base.site, None, check, print, mode, attached=True)


if __name__ == "__main__":
    main(sys.argv[1])
