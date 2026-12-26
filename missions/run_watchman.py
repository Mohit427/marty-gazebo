#!/usr/bin/env python3
"""run_watchman.py: your watchman mission, unchanged, with Gazebo's PID gains.

    python3 ~/AUV/marty-gazebo/missions/run_watchman.py

It loads ~/AUV/my_missions/watchman_mission.py and swaps only the gains it sends to pecka.
Another folder or gains file: run_watchman.py --missions FOLDER --gains FILE
"""
import argparse
import sys
from pathlib import Path
import rclpy
import yaml

REPO = Path(__file__).resolve().parent.parent
ap = argparse.ArgumentParser()
ap.add_argument("--missions", default="~/AUV/my_missions")
ap.add_argument("--gains", default=str(REPO / "config" / "gains.yaml"))
args = ap.parse_args()
sys.path.insert(0, str(Path(args.missions).expanduser()))
import watchman_mission as mission  # noqa: E402

GAINS = yaml.safe_load(open(args.gains))
NAME = {mission.HEAVE: "heave", mission.YAW: "yaw"}


def main():
    rclpy.init()
    node = mission.Watchman()
    send = node.pub_pid.publish

    def send_ours(msg):                      # stands between the mission and pecka
        for key, value in GAINS[NAME[msg.dof]].items():
            setattr(msg, key, float(value))
        send(msg)
    node.pub_pid.publish = send_ours
    try:
        while rclpy.ok() and not node.finished:
            rclpy.spin_once(node)
    except KeyboardInterrupt:
        node.let_go()


if __name__ == "__main__":
    main()
