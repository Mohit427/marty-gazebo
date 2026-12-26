#!/usr/bin/env python3
"""gz_bridge.py: the translator between Gazebo's Marty and pecka_tvmc.

    /marty/imu    -> /imu/data                  axes converted, noise added
    /marty/truth  -> /sensors/depth             metres, positive = deeper, noise added
                  -> /diagnostics/hull_back     exact position, for the referee
                  -> /diagnostics/hull_front
    pecka_tvmc/thrust_raw (-100..100, T1..T7) -> 7 motor topics, in newtons

Axes. Gazebo: world is east-north-up, body is x forward, y left, z up.
Our system (from Stonefish): world is north-east-down, body is x right, y back, z down.
"""
from pathlib import Path
import numpy as np
import rclpy
import yaml
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import Imu
from std_msgs.msg import Float32, Float32MultiArray, Float64

NUMBERS = Path(__file__).resolve().parent.parent / "config" / "marty_numbers.yaml"
WORLD = np.array([[0, 1, 0], [1, 0, 0], [0, 0, -1]], float)      # ENU world -> NED world
BODY = np.array([[0, -1, 0], [-1, 0, 0], [0, 0, -1]], float)     # our body axes <-> ROS body axes
PRESSURE_SENSOR = np.array([0, 0, 0.11391])                      # on Marty: forward, left, up
MARKERS = {"hull_back": np.array([-0.0237, 0, -0.11391]), "hull_front": np.array([-0.28, 0, -0.11391])}


def vec(v):
    return np.array([v.x, v.y, v.z])


def fill(msg, values):
    for name, value in zip(msg.get_fields_and_field_types(), values):
        setattr(msg, name, float(value))


class GzBridge(Node):
    def __init__(self):
        super().__init__("gz_bridge")
        def get(name, default):
            return self.declare_parameter(name, default).value
        self.names = get("thrusters", ["lb", "lf", "rb", "rf", "tl", "tr", "tb"])
        self.order = get("order", [1, 3, 0, 2, 4, 5, 6])
        self.signs = np.array(get("signs", [-1.0, 1.0, -1.0, 1.0, 1.0, 1.0, 1.0]))
        self.max_force = get("max_force_n", 28.73)
        self.lag = get("motor_lag_s", 0.2)
        self.depth_noise = get("depth_noise_m", 0.002)
        self.angle_noise = np.array(get("angle_noise_rad", [0.0035, 0.0035, 0.0175]))
        self.gyro_noise, self.accel_noise = get("gyro_noise", 0.05), get("accel_noise", 0.1)
        self.yaw_drift = get("yaw_drift", 0.0)
        seed = get("seed", 1)
        self.rng = np.random.default_rng(seed if seed >= 0 else None)
        placed = yaml.safe_load(open(NUMBERS))["thrusters"]
        self.places = np.array([placed[n]["xyz"] for n in self.names])

        self.wanted = np.zeros(7)      # newtons asked for by pecka
        self.force = np.zeros(7)       # newtons the motors give now
        self.wet = np.zeros(7)         # 1 under water, 0 in air
        self.last_thrust = None
        self.first_stamp = None

        best = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.pub_imu = self.create_publisher(Imu, "/imu/data", best)
        self.pub_depth = self.create_publisher(Float32, "/sensors/depth", best)
        self.pub_marker = {m: self.create_publisher(Odometry, f"/diagnostics/{m}", best) for m in MARKERS}
        self.pub_motor = [self.create_publisher(Float64, f"/model/marty/joint/{n}/cmd_thrust", 10) for n in self.names]
        self.create_subscription(Imu, "/marty/imu", self.on_imu, best)
        self.create_subscription(Odometry, "/marty/truth", self.on_truth, best)
        self.create_subscription(Float32MultiArray, "pecka_tvmc/thrust_raw", self.on_thrust, 50)
        self.dt = 0.01
        self.create_timer(self.dt, self.run_motors)
        self.get_logger().info(f"gz_bridge up | order {self.order} | signs {self.signs.tolist()}")

    # 1. IMU: turn the axes, add noise
    def on_imu(self, msg):
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.first_stamp = self.first_stamp if self.first_stamp is not None else t
        q = msg.orientation
        exact = WORLD @ Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix() @ BODY
        wrong = self.rng.normal(0, 1, 3) * self.angle_noise
        wrong[2] += self.yaw_drift * (t - self.first_stamp)
        out = Imu()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = "imu_link"
        fill(out.orientation, (Rotation.from_euler("z", wrong[2]) * Rotation.from_matrix(exact)
                               * Rotation.from_euler("xy", wrong[:2])).as_quat())
        fill(out.angular_velocity, BODY @ vec(msg.angular_velocity) + self.rng.normal(0, 1, 3) * self.gyro_noise)
        fill(out.linear_acceleration, BODY @ vec(msg.linear_acceleration) + self.rng.normal(0, 1, 3) * self.accel_noise)
        self.pub_imu.publish(out)

    # 2. Exact position -> depth for pecka, truth for the referee
    def on_truth(self, msg):
        q = msg.pose.pose.orientation
        turn = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix()
        here = vec(msg.pose.pose.position)
        depth = -(here + turn @ PRESSURE_SENSOR)[2] + self.rng.normal() * self.depth_noise
        self.pub_depth.publish(Float32(data=float(max(0.0, depth))))
        self.wet = ((here + self.places @ turn.T)[:, 2] < 0).astype(float)
        stamp = self.get_clock().now().to_msg()
        for name, place in MARKERS.items():
            out = Odometry()
            out.header.stamp, out.header.frame_id, out.child_frame_id = stamp, "world_ned", name
            fill(out.pose.pose.position, WORLD @ (here + turn @ place))
            fill(out.pose.pose.orientation, Rotation.from_matrix(WORLD @ turn @ BODY).as_quat())
            spin = vec(msg.twist.twist.angular)
            fill(out.twist.twist.linear, BODY @ (vec(msg.twist.twist.linear) + np.cross(spin, place)))
            fill(out.twist.twist.angular, BODY @ spin)
            self.pub_marker[name].publish(out)

    # 3. pecka's thrust -> newtons for each motor
    def on_thrust(self, msg):
        if len(msg.data) != 7:
            self.get_logger().warn(f"expected 7 thrusts, got {len(msg.data)}", throttle_duration_sec=2.0)
            return
        t = np.clip(np.array(msg.data)[self.order], -100, 100)
        self.wanted = self.signs * t / 100.0 * self.max_force
        self.last_thrust = self.get_clock().now()

    def run_motors(self):
        """100 times a second: each motor moves part of the way to what was asked."""
        silent = self.last_thrust is None or (self.get_clock().now() - self.last_thrust).nanoseconds > 5e8
        goal = np.zeros(7) if silent else self.wanted
        self.force += (goal - self.force) * min(1.0, self.dt / max(self.lag, self.dt))
        for pub, newtons in zip(self.pub_motor, self.force * self.wet):      # no push in air
            pub.publish(Float64(data=float(newtons)))


def main():
    rclpy.init()
    node = GzBridge()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    except Exception:
        if rclpy.ok():         # a real error; while closing, a last message may fail harmlessly
            raise
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
