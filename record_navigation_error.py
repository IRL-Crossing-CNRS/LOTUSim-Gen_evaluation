#!/usr/bin/env python3
"""Record a vehicle's navigation output next to its ground truth, during a run.

Subscribes to /<world>/<agent>/navigation (nav_msgs/Odometry, whatever block
publishes it) and to /<world>/poses (the simulator's ground truth), and writes
one CSV row per navigation message: wall time, estimated x, y, yaw (ENU), and
the latest true x, y, yaw.

    python3 record_navigation_error.py --world energy --agent wamv_xdyn0 --out nav_error.csv
"""

import argparse
import csv
import math
import time

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node

from lotusim_msgs.msg import VesselPositionArray


def yaw(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class Recorder(Node):
    def __init__(self, world, agent, out):
        super().__init__("navigation_error_recorder")
        self._agent = agent
        self._truth = None
        self._f = open(out, "w", newline="")
        self._w = csv.writer(self._f)
        self._w.writerow(["wall_s", "x", "y", "yaw", "x_true", "y_true", "yaw_true"])
        self.create_subscription(VesselPositionArray, f"/{world}/poses", self._on_truth, 10)
        self.create_subscription(Odometry, f"/{world}/{agent}/navigation", self._on_nav, 10)

    def _on_truth(self, msg):
        for v in msg.vessels:
            if v.vessel_name == self._agent:
                self._truth = v.pose

    def _on_nav(self, msg):
        if self._truth is None:
            return
        p, t = msg.pose.pose, self._truth
        self._w.writerow([f"{time.time():.3f}", f"{p.position.x:.4f}", f"{p.position.y:.4f}",
                          f"{yaw(p.orientation):.5f}", f"{t.position.x:.4f}", f"{t.position.y:.4f}",
                          f"{yaw(t.orientation):.5f}"])
        self._f.flush()


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--world", default="energy")
    ap.add_argument("--agent", default="wamv_xdyn0")
    ap.add_argument("--out", required=True)
    args = ap.parse_args()
    rclpy.init()
    node = Recorder(args.world, args.agent, args.out)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass


if __name__ == "__main__":
    main()
