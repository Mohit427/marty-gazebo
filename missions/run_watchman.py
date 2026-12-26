#!/usr/bin/env python3
"""run_watchman.py: the watchman mission with Gazebo's PID gains.

    python3 missions/run_watchman.py

It loads watchman_mission.py from this folder and swaps only the gains it sends to pecka.
To use a copy from somewhere else, or other gains:
    python3 missions/run_watchman.py --missions FOLDER --gains FILE
"""
import argparse
import sys
from pathlib import Path
import rclpy
import yaml

REPO = Path(__file__).resolve().parent.parent
ap = argparse.ArgumentParser()
ap.add_argument("--missions", default=str(REPO / "missions"))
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
