#!/usr/bin/env python3
"""water_filter.py: put water between Marty's front camera and the world.

    /marty/front/image + /marty/front/depth_image  ->  /oak/rgb/image_raw

For red, green and blue separately:
    seen = real colour * fade + water colour * (1 - fade),   fade = e^(-strength * distance)

The launch file starts this. Change the water while it runs:
    ros2 param set /water_filter water murky        (clear or murky, from config/water.yaml)
"""
from array import array
from pathlib import Path
import cv2
import numpy as np
import rclpy
import yaml
from rcl_interfaces.msg import SetParametersResult
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

LOOKS = Path(__file__).resolve().parent.parent / "config" / "water.yaml"
FIELD_OF_VIEW = 71.4        # degrees, as in model.sdf
FAR = 60.0                  # metres; past this it is only water
STEP = 0.02                 # metres between two rows of the table


class WaterFilter(Node):
    def __init__(self):
        super().__init__("water_filter")
        self.looks = yaml.safe_load(open(LOOKS))
        self.rng = np.random.default_rng(1)
        self.picture = self.depth = self.slant = None
        self.use(self.declare_parameter("water", "clear").value)
        self.add_on_set_parameters_callback(self.on_change)
        self.pub = self.create_publisher(Image, "/oak/rgb/image_raw", 5)
        self.create_subscription(Image, "/marty/front/image", self.on_picture, qos_profile_sensor_data)
        self.create_subscription(Image, "/marty/front/depth_image", self.on_depth, qos_profile_sensor_data)

    def use(self, name):
        """Work out fade and haze once for every distance, then only look them up."""
        look = self.looks[name]
        distance = np.arange(0, FAR + STEP, STEP)[:, None]
        fade = np.exp(-distance * np.array(look["fade"]))
        self.fade = fade.astype(np.float32)
        self.haze = (255 * np.array(look["colour"]) * (1 - fade)).astype(np.float32)
        self.softness = (1 - fade[:, 1:2]).astype(np.float32)       # 0 near, 1 far
        self.blur = look["blur"]
        self.grain = 255 * look["grain"]
        self.get_logger().info(f"water: {name} {look}")

    def on_change(self, params):
        for p in params:
            if p.name == "water":
                if p.value not in self.looks:
                    return SetParametersResult(successful=False, reason=f"choose from {list(self.looks)}")
                self.use(p.value)
        return SetParametersResult(successful=True)

    # A picture and its distances arrive separately. Work once both have the same time stamp.
    def on_picture(self, msg):
        self.picture = msg
        self.work()

    def on_depth(self, msg):
        self.depth = msg
        self.work()

    def work(self):
        p, d = self.picture, self.depth
        if p is None or d is None or p.header.stamp != d.header.stamp:
            return
        self.picture = self.depth = None
        real = np.frombuffer(p.data, np.uint8).reshape(p.height, p.width, 3).astype(np.float32)
        ahead = np.frombuffer(d.data, np.float32).reshape(d.height, d.width)
        if self.slant is None:              # depth is measured straight ahead; light travels along the slant
            f = p.width / 2 / np.tan(np.radians(FIELD_OF_VIEW / 2))
            x, y = np.meshgrid(np.arange(p.width) - p.width / 2, np.arange(p.height) - p.height / 2)
            self.slant = np.sqrt(1 + (x / f) ** 2 + (y / f) ** 2).astype(np.float32)
        distance = np.clip(np.nan_to_num(ahead, nan=FAR, posinf=FAR, neginf=0.0) * self.slant, 0, FAR)
        row = (distance / STEP).astype(np.int32)

        seen = real * self.fade.take(row, axis=0) + self.haze.take(row, axis=0)
        if self.blur > 0:
            soft = self.softness.take(row, axis=0)
            seen += soft * (cv2.GaussianBlur(seen, (0, 0), self.blur) - seen)
        if self.grain > 0:
            seen += cv2.randn(np.empty(seen.shape, np.float32), 0, self.grain)

        out = Image(header=p.header, height=p.height, width=p.width, encoding="rgb8", step=p.width * 3)
        # array("B") matters: given plain bytes, ROS checks each one, which takes 85 ms a picture
        out.data = array("B", np.clip(seen, 0, 255).astype(np.uint8).tobytes())
        self.pub.publish(out)


def main():
    rclpy.init()
    try:
        rclpy.spin(WaterFilter())
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    except Exception:
        if rclpy.ok():
            raise


if __name__ == "__main__":
    main()
