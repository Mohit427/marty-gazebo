#!/usr/bin/env python3
"""check_run.py: the referee. Start it BEFORE the mission; it judges with ground truth."""
import math
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from nav_msgs.msg import Odometry
from std_msgs.msg import String

DEPTH = 1.0                  # must match DEPTH in first_mission.py
ODOM_BELOW_SENSOR = 0.23     # this marker sits 0.23 m lower than the pressure sensor


def yaw_deg(q):
    return math.degrees(math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2)))


class Referee(Node):
    def __init__(self):
        super().__init__("referee")
        best = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.state, self.log = None, []
        self.create_subscription(String, "/mission/state", self.on_state, 10)
        self.create_subscription(Odometry, "/diagnostics/hull_back", self.on_truth, best)

    def on_state(self, msg):
        self.state = msg.data

    def on_truth(self, msg):
        if self.state:               # one row per sample: state, x, y, depth, yaw
            p = msg.pose.pose
            self.log.append((self.state, p.position.x, p.position.y,
                             p.position.z - ODOM_BELOW_SENSOR, yaw_deg(p.orientation)))


def verdict(state, log):
    if not log:
        print("FAIL  no ground truth received: is the simulator running?")
        return
    rows = {s: [r for r in log if r[0] == s] for s in ("dive", "forward", "hold")}
    checks = [("mission reached done", state == "done", state)]
    deepest = max(r[3] for r in log)
    checks.append(("never deeper than target + 0.3 m", deepest < DEPTH + 0.3, f"{deepest:.2f} m"))
    if rows["forward"] and rows["hold"]:
        a, b = rows["forward"][0], rows["hold"][-1]
        yaw = math.radians(a[4])             # Marty's front is his body -y axis
        ahead = (b[1] - a[1]) * math.sin(yaw) - (b[2] - a[2]) * math.cos(yaw)
        checks.append(("swam forward at least 1 m", ahead > 1.0, f"{ahead:.2f} m"))
        moving = rows["forward"] + rows["hold"]
        turn = max(abs((r[4] - a[4] + 180) % 360 - 180) for r in moving)
        checks.append(("heading stayed within 10 deg", turn < 10, f"{turn:.1f} deg"))
        err = max(abs(r[3] - DEPTH) for r in moving)
        checks.append(("depth stayed within 0.15 m", err < 0.15, f"{err:.2f} m"))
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
    except KeyboardInterrupt:
        print("stopped early; judging what was recorded")
    verdict(node.state, node.log)


if __name__ == "__main__":
    main()
