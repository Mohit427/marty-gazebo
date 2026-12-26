#!/usr/bin/env python3
"""check_watchman.py: referee for watchman_mission.py. Start it BEFORE the mission.

It judges with ground truth. Add a file name to also save every sample:
    python3 check_watchman.py run.csv
"""
import csv
import math
import sys
import rclpy
from check_run import Referee   # the same ears as the first referee

PATROL_DEPTH, RISE_DEPTH, LOOK_ANGLE = 1.0, 0.4, 60.0   # must match watchman_mission.py
ORDER = ["dive", "swim_out", "look_left", "look_right", "turn_home", "swim_home", "rise", "done"]


def turned(now, start):
    return (now - start + 180) % 360 - 180


def verdict(state, log):
    if not log:
        print("FAIL  no ground truth received: is the simulator running?")
        return
    seen = [s for s in dict.fromkeys(r[0] for r in log) if s != "wait"]
    checks = [("all states ran, in order", seen == ORDER, " ".join(seen))]
    if seen == ORDER:
        rows = {s: [r for r in log if r[0] == s] for s in ORDER}
        start, far, end = rows["swim_out"][0], rows["swim_out"][-1], rows["swim_home"][-1]
        out = math.dist(start[1:3], far[1:3])
        checks.append(("swam out at least 3 m", out > 3.0, f"{out:.2f} m"))
        for name, goal in (("look_left", -LOOK_ANGLE), ("look_right", LOOK_ANGLE), ("turn_home", 180.0)):
            got = turned(rows[name][-1][4], start[4])
            checks.append((f"{name} within 10 deg of {goal:.0f}", abs(turned(got, goal)) < 10, f"{got:.0f} deg"))
        patrol = [r for s in ORDER[1:6] for r in rows[s]]
        err = max(abs(r[3] - PATROL_DEPTH) for r in patrol)
        checks.append(("patrol depth within 0.15 m", err < 0.15, f"{err:.2f} m off at worst"))
        miss = math.dist(start[1:3], end[1:3])
        checks.append(("came home within 1 m", miss < 1.0, f"{miss:.2f} m away"))
        last = rows["done"][-1][3]
        checks.append(("rose to 0.4 m, within 0.15 m", abs(last - RISE_DEPTH) < 0.15, f"{last:.2f} m"))
    for name, ok, value in checks:
        print(f"{'PASS' if ok else 'FAIL'}  {name:34s} {value}")
    print("RESULT:", "PASS" if all(c[1] for c in checks) else "FAIL")


def main():
    rclpy.init()
    node = Referee()
    print("referee waiting for the mission...")
    try:
        while rclpy.ok() and node.state not in ("done", "aborted"):
            rclpy.spin_once(node, timeout_sec=0.5)
        for _ in range(10):                     # a few last samples
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        print("stopped early; judging what was recorded")
    verdict(node.state, node.log)
    if len(sys.argv) > 1:
        with open(sys.argv[1], "w", newline="") as f:
            csv.writer(f).writerows([("state", "x", "y", "depth", "yaw")] + node.log)


if __name__ == "__main__":
    main()
