#!/usr/bin/env python3
"""Record /Odometry_ori of cm_liuw_slam to a TUM trajectory file.

Usage: record_odometry.py <out.tum>   (stops on SIGINT/SIGTERM)
"""
import sys

import rospy
from nav_msgs.msg import Odometry


def main():
    out = open(sys.argv[1], "w")

    def callback(msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        out.write("%.6f %.6f %.6f %.6f %.9f %.9f %.9f %.9f\n"
                  % (msg.header.stamp.to_sec(), p.x, p.y, p.z, q.x, q.y, q.z, q.w))
        out.flush()

    rospy.init_node("odometry_recorder", disable_signals=False)
    rospy.Subscriber("/Odometry_ori", Odometry, callback, queue_size=10000)
    rospy.on_shutdown(out.close)
    rospy.spin()


if __name__ == "__main__":
    main()
