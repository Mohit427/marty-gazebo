#!/usr/bin/env python3
"""find_colour.py: where is a colour in Marty's front camera?

    python3 ~/AUV/marty-gazebo/vision/find_colour.py --colour yellow

It publishes /vision/target (geometry_msgs/PointStamped) for every picture:
    point.x  degrees to the right (negative = left)
    point.y  degrees down (negative = up)
    point.z  how much of the picture it fills, 0 to 1 (0 = not seen)
A state machine can turn towards point.x and stop when point.z is big enough.
"""
import argparse
import numpy as np
import rclpy
from geometry_msgs.msg import PointStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

FIELD_OF_VIEW = 71.4       # degrees, left to right, as in model.sdf
SMALLEST = 0.0002          # ignore specks smaller than this share of the picture
RULES = {                  # each takes red, green and blue (0 to 1)
    "red": lambda r, g, b: (r > 0.25) & (r > 2.0 * g) & (r > 2.0 * b),
    "orange": lambda r, g, b: (r > 0.4) & (r > 1.5 * g) & (g > 1.5 * b) & (g > 0.15),
    "yellow": lambda r, g, b: (r > 0.35) & (g > 0.3) & (r < 1.6 * g) & (g > 2.0 * b),
    "blue": lambda r, g, b: (b > 0.3) & (b > 2.0 * r) & (b > 2.0 * g),
}


class Finder(Node):
    def __init__(self, colour):
        super().__init__("find_colour")
        self.colour, self.rule = colour, RULES[colour]
        self.pub = self.create_publisher(PointStamped, "/vision/target", 10)
        self.create_subscription(Image, "/oak/rgb/image_raw", self.on_image, qos_profile_sensor_data)

    def on_image(self, msg):
        picture = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, 3) / 255.0
        rows, cols = np.nonzero(self.rule(picture[..., 0], picture[..., 1], picture[..., 2]))
        out = PointStamped()
        out.header = msg.header
        share = len(rows) / (msg.width * msg.height)
        if share > SMALLEST:
            focal = msg.width / 2 / np.tan(np.radians(FIELD_OF_VIEW / 2))       # in pixels
            out.point.x = float(np.degrees(np.arctan((cols.mean() - msg.width / 2) / focal)))
            out.point.y = float(np.degrees(np.arctan((rows.mean() - msg.height / 2) / focal)))
            out.point.z = share
            text = f"{self.colour}: {abs(out.point.x):.0f} deg {'right' if out.point.x > 0 else 'left'}, fills {share:.2%}"
        else:
            text = f"{self.colour}: not seen"
        self.pub.publish(out)
        self.get_logger().info(text, throttle_duration_sec=1.0)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--colour", default="yellow", choices=RULES)
    args = ap.parse_args()
    rclpy.init()
    try:
        rclpy.spin(Finder(args.colour))
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass


if __name__ == "__main__":
    main()
