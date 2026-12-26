#!/usr/bin/env python3
"""show_cameras.py: a window with Marty's front camera, without water (left) and with water (right).

    python3 ~/AUV/marty-gazebo/vision/show_cameras.py          press q in the window to close it
"""
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

VIEWS = {"/marty/front/image": "Gazebo, no water", "/oak/rgb/image_raw": "What Marty sees"}


def main():
    rclpy.init()
    node = Node("show_cameras")
    latest = {t: np.zeros((360, 640, 3), np.uint8) for t in VIEWS}

    def keep(topic):
        def on_image(msg):
            latest[topic] = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, 3)[..., ::-1].copy()
        return on_image
    for topic in VIEWS:
        node.create_subscription(Image, topic, keep(topic), qos_profile_sensor_data)
    title = "Marty's front camera"
    cv2.namedWindow(title, cv2.WINDOW_NORMAL)
    cv2.resizeWindow(title, 1280, 360)
    appeared = False              # a new window takes a moment to show up
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.03)
            both = np.hstack([cv2.putText(latest[t].copy(), name, (12, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.7,
                                          (255, 255, 255), 2) for t, name in VIEWS.items()])
            cv2.imshow(title, both)
            key = cv2.waitKey(1)
            visible = cv2.getWindowProperty(title, cv2.WND_PROP_VISIBLE) >= 1
            if key == ord("q") or (appeared and not visible):       # q, or the window was closed
                break
            appeared = appeared or visible
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass


if __name__ == "__main__":
    main()
