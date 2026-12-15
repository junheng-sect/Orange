#!/usr/bin/env python3
"""通过手动话题预收，最后发零并静置。"""
from pathlib import Path
import time

import rospy
from std_msgs.msg import Int32
import yaml


def main():
    c = yaml.safe_load(Path(__file__).with_name("winch.yaml").read_text())["prewind"]
    rospy.init_node("prewind", disable_rosout=True)
    pub = rospy.Publisher("/winch/manual_duty", Int32, queue_size=1)
    while not rospy.is_shutdown() and not pub.get_num_connections():
        time.sleep(0.02)
    if rospy.is_shutdown():
        return
    end = time.monotonic() + c["duration_s"]
    try:
        while not rospy.is_shutdown() and time.monotonic() < end:
            pub.publish(c["duty"])
            time.sleep(max(0, min(c["interval_s"], end - time.monotonic())))
    finally:
        pub.publish(0)
        time.sleep(c["settle_s"])


if __name__ == "__main__":
    main()
