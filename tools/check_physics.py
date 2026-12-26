#!/usr/bin/env python3
"""check_physics.py: does Gazebo's Marty weigh, sink and turn as his numbers say?

Start this FIRST, then in another terminal:
    ros2 launch ~/AUV/marty-gazebo/launch/pool.launch.py gui:=false cameras:=none pecka:=false

It pushes Marty with known forces, then finds the mass that best explains how he moved.
"""
from pathlib import Path
import numpy as np
import rclpy
import yaml
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from scipy.optimize import minimize_scalar
from scipy.spatial.transform import Rotation
from std_msgs.msg import Float32MultiArray

REPO = Path(__file__).resolve().parent.parent
N = yaml.safe_load(open(REPO / "config" / "marty_numbers.yaml"))
B = yaml.safe_load(open(REPO / "config" / "bridge.yaml"))["gz_bridge"]["ros__parameters"]
FMAX, LAG, G = B["max_force_n"], B["motor_lag_s"], 9.8
WEIGHT = (N["mass"] - N["water_density"] * N["volume"]) * G      # newtons, downwards in water
S = 0.707
UP, AHEAD, SPIN = np.array([0, 0, 0, 0, -1, -1, -1]), np.array([S, S, -S, -S, 0, 0, 0]), np.array([S, -S, -S, S, 0, 0, 0])


class Check(Node):
    def __init__(self):
        super().__init__("check_physics")
        self.rows = []
        self.pub = self.create_publisher(Float32MultiArray, "pecka_tvmc/thrust_raw", 50)
        self.create_subscription(Odometry, "/marty/truth", self.on_truth, QoSProfile(depth=50, reliability=ReliabilityPolicy.BEST_EFFORT))

    def on_truth(self, m):
        p, q = m.pose.pose.position, m.pose.pose.orientation
        self.rows.append([m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, p.x, p.y, p.z,
                          *Rotation.from_quat([q.x, q.y, q.z, q.w]).as_euler("ZYX")])     # yaw pitch roll

    def run(self, seconds, thrust=None):
        """Send this thrust for this much simulated time; return what Marty did."""
        while not self.rows:
            rclpy.spin_once(self, timeout_sec=0.1)
        first, t0 = len(self.rows), self.rows[-1][0]
        while self.rows[-1][0] < t0 + seconds:
            if thrust is not None:
                self.pub.publish(Float32MultiArray(data=[float(x) for x in thrust]))
            rclpy.spin_once(self, timeout_sec=0.02)
        r = np.array(self.rows[first:])
        r[:, 4] = np.unwrap(r[:, 4])
        return r


def best_mass(t, moved, push, constant, drag, guess, speed=0.0):
    """Try many masses; keep the one whose predicted motion is closest to the real one."""
    def path(mass):
        x, v, force = 0.0, speed, 0.0
        out, clock, dt = [], t[0], 0.002
        for goal in t:
            while clock < goal:
                force += (push - force) * dt / LAG
                v += (force + constant - drag * v * abs(v)) / mass * dt
                x += v * dt
                clock += dt
            out.append(x)
        return np.array(out)
    return minimize_scalar(lambda m: ((path(m) - moved) ** 2).sum(), bounds=(guess * 0.2, guess * 5), method="bounded").x


def main():
    rclpy.init()
    c = Check()
    print("waiting for Gazebo...")
    results = []
    def judge(name, got, want, limit, unit):
        ok = abs(got - want) <= limit
        results.append(ok)
        print(f"{'PASS' if ok else 'FAIL'}  {name:36s} {got:7.2f} {unit:6s} expected {want:.2f} +- {limit:.2f}")

    r = c.run(14)                                               # no thrust: he sinks to the floor
    mid = r[(r[:, 3] < -0.7) & (r[:, 3] > -1.5)]
    judge("sinking speed", -np.polyfit(mid[:, 0], mid[:, 3], 1)[0], (WEIGHT / N["drag"][2]) ** 0.5, 0.05, "m/s")
    tilt = np.degrees(np.arctan2(N["cob"][0] - N["cog"][0], N["cob"][2] - N["cog"][2]))
    judge("nose-up tilt while sinking", -np.degrees(mid[:, 5].mean()), tilt, 5, "deg")

    r = c.run(2.5, UP * 40)                                     # straight up from the floor
    m = best_mass(r[:, 0], r[:, 3] - r[0, 3], 3 * 0.4 * FMAX, -WEIGHT, N["drag"][2], 30)
    judge("mass he acts like, up and down", m, N["mass"] + N["added_mass"][2], 5, "kg")

    hover = UP * WEIGHT / (3 * FMAX) * 100
    c.run(5, hover)                                             # stop, then turn on the spot
    r = c.run(2, hover + SPIN * 20)
    arms = np.array([N["thrusters"][n]["xyz"] for n in B["thrusters"]]), np.array([N["thrusters"][n]["push"] for n in B["thrusters"]])
    torque = (np.cross(*arms)[:, 2] * np.array(B["signs"]) * (SPIN * 20)[B["order"]] / 100 * FMAX).sum()
    m = best_mass(r[:, 0], np.sign(torque) * (r[:, 4] - r[0, 4]), abs(torque), 0, N["turn_drag"][2], 1.5)
    judge("turning inertia", m, N["inertia"][2] + N["added_inertia"][2], 0.4, "kg m2")

    c.run(7, hover)
    before = c.run(0.6, hover)
    r = c.run(2.5, hover + AHEAD * 40)                          # forwards
    nose = [np.cos(r[0, 4]), np.sin(r[0, 4])]
    speed = np.polyfit(before[:, 0], before[:, 1:3] @ nose, 1)[0]      # he may still be drifting
    ahead = (r[:, 1:3] - r[0, 1:3]) @ nose
    print(f"      (before the push: drifting {speed:.2f} m/s; during it: turned {np.degrees(np.ptp(r[:, 4])):.0f} deg, nose-up {-np.degrees(r[:, 5]).min():.0f} to {-np.degrees(r[:, 5]).max():.0f} deg)")
    m = best_mass(r[:, 0], ahead, 4 * S * S * 0.4 * FMAX, 0, N["drag"][0], 27, speed)
    judge("mass he acts like, forwards", m, N["mass"] + N["added_mass"][0], 5, "kg")
    print("RESULT:", "PASS" if all(results) else "FAIL")


if __name__ == "__main__":
    main()
