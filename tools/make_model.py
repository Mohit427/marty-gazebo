#!/usr/bin/env python3
"""make_model.py: write models/marty/model.sdf from config/marty_numbers.yaml.

    python3 tools/make_model.py

Change a number in marty_numbers.yaml, run this, and start Gazebo again.
Do not edit model.sdf by hand: this script overwrites it.
"""
from pathlib import Path
import numpy as np
import yaml

REPO = Path(__file__).resolve().parent.parent
Q = 1.570796
PROP_MASS = 0.01        # kg each, taken off the body so the total stays right
LOOKS = {"hull_visual": "0.75 0.85 0.9 1", "frame": "0.12 0.12 0.14 1", "float": "0.95 0.75 0.1 1",
         "weights": "0.6 0.6 0.62 1", "thruster-case": "0.05 0.05 0.06 1"}


def text(v):
    return " ".join(f"{x:.6g}" for x in v)


def look(name):
    colour = next((c for key, c in LOOKS.items() if key in name), "0.45 0.45 0.48 1")
    return f"<material><ambient>{colour}</ambient><diffuse>{colour}</diffuse><specular>0.2 0.2 0.2 1</specular></material>"


def boxes(n):
    """Three boxes for floating and bumping: two side plates and a middle block.
    Together they have exactly Marty's volume and his centre of buoyancy."""
    low, high = np.array(n["size"])
    thick = 0.012
    plate = np.array([high[0] - low[0], thick, high[2] - low[2]])
    middle = (low + high) / 2
    left = n["volume"] - 2 * plate.prod()
    centre = (n["volume"] * np.array(n["cob"]) - 2 * plate.prod() * middle * [1, 0, 1]) / left
    block = np.array([0.30, 0.17, left / (0.30 * 0.17)])
    side = high[1] - thick / 2
    return [("left_plate", [middle[0], side, middle[2]], plate),
            ("right_plate", [middle[0], -side, middle[2]], plate), ("hulls", centre, block)]


def camera(name, topic, pose, width, height, fov_deg, kind="camera"):
    return f"""
      <sensor name="{name}" type="{kind}">
        <pose>{pose}</pose>
        <topic>{topic}</topic>
        <update_rate>30</update_rate>
        <always_on>1</always_on>
        <camera>
          <horizontal_fov>{np.radians(fov_deg):.5f}</horizontal_fov>
          <image><width>{width}</width><height>{height}</height><format>R8G8B8</format></image>
          <clip><near>0.05</near><far>60</far></clip>
        </camera>
      </sensor>"""


def main():
    n = yaml.safe_load(open(REPO / "config" / "marty_numbers.yaml"))
    visuals = "".join(f"""
      <visual name="{p['name']}">
        <pose>{text(p['xyz'])} {text(p['rpy'])}</pose>
        <geometry><mesh><uri>model://marty/meshes/{p['mesh']}</uri><scale>{text([p['scale']] * 3)}</scale></mesh></geometry>
        {look(p['name'])}
      </visual>""" for p in n["parts"])
    collisions = "".join(f"""
      <collision name="{name}"><pose>{text(c)} 0 0 0</pose><geometry><box><size>{text(s)}</size></box></geometry></collision>"""
                         for name, c, s in boxes(n))
    props = ""
    for name, t in n["thrusters"].items():
        props += f"""
    <link name="{name}_prop">
      <pose>{text(t['xyz'])} 0 0 0</pose>
      <inertial><mass>{PROP_MASS}</mass><inertia><ixx>1e-4</ixx><iyy>1e-4</iyy><izz>1e-4</izz></inertia></inertial>
    </link>
    <joint name="{name}" type="revolute">
      <parent>base_link</parent><child>{name}_prop</child>
      <axis><xyz>{text(t['push'])}</xyz><limit><lower>-1e12</lower><upper>1e12</upper><effort>1e6</effort></limit></axis>
    </joint>
    <plugin filename="ignition-gazebo-thruster-system" name="ignition::gazebo::systems::Thruster">
      <namespace>marty</namespace>
      <joint_name>{name}</joint_name>
      <fluid_density>{n['water_density']}</fluid_density>
      <propeller_diameter>0.076</propeller_diameter>
      <thrust_coefficient>0.88</thrust_coefficient>
      <velocity_control>true</velocity_control>
    </plugin>"""
    i, c, a, ai, d, td = (n[k] for k in ("inertia", "inertia_cross", "added_mass", "added_inertia", "drag", "turn_drag"))
    sdf = f"""<?xml version="1.0"?>
<!-- Written by tools/make_model.py. Do not edit by hand. Axes: x forward, y left, z up. -->
<sdf version="1.9">
  <model name="marty">
    <link name="base_link">
      <inertial>
        <pose>{text(n['cog'])} 0 0 0</pose>
        <mass>{n['mass'] - PROP_MASS * len(n['thrusters']):.4f}</mass>
        <inertia><ixx>{i[0]}</ixx><iyy>{i[1]}</iyy><izz>{i[2]}</izz><ixy>{c[0]}</ixy><ixz>{c[1]}</ixz><iyz>{c[2]}</iyz></inertia>
      </inertial>{visuals}{collisions}
      <sensor name="imu" type="imu">
        <pose>0.132237 0 0.11391 0 0 0</pose>
        <topic>/marty/imu</topic>
        <update_rate>20</update_rate>
        <always_on>1</always_on>
        <imu><orientation_reference_frame><localization>ENU</localization></orientation_reference_frame></imu>
      </sensor>{camera('front_camera', '/marty/front', '0.272858 0 0 0 0 0', 640, 360, 71.4, 'rgbd_camera')}{camera('down_camera', '/marty/down/image', f'-0.075 0 -0.05 0 {Q} 0', 1280, 720, 61.24)}
    </link>{props}
    <!-- Drag and added mass. Negative, because they push back.
         Coriolis is off on purpose: Gazebo 6.18 seems to apply it with the wrong sign, which made
         Marty's nose bob more and more while swimming. See "Known limits" in the README. -->
    <plugin filename="ignition-gazebo-hydrodynamics-system" name="ignition::gazebo::systems::Hydrodynamics">
      <link_name>base_link</link_name>
      <water_density>{n['water_density']}</water_density>
      <disable_coriolis>true</disable_coriolis>
      <xDotU>{-a[0]}</xDotU><yDotV>{-a[1]}</yDotV><zDotW>{-a[2]}</zDotW>
      <kDotP>{-ai[0]}</kDotP><mDotQ>{-ai[1]}</mDotQ><nDotR>{-ai[2]}</nDotR>
      <xUabsU>{-d[0]}</xUabsU><yVabsV>{-d[1]}</yVabsV><zWabsW>{-d[2]}</zWabsW>
      <kPabsP>{-td[0]}</kPabsP><mQabsQ>{-td[1]}</mQabsQ><nRabsR>{-td[2]}</nRabsR>
    </plugin>
    <!-- The exact position, for the referee and the depth sensor -->
    <plugin filename="ignition-gazebo-odometry-publisher-system" name="ignition::gazebo::systems::OdometryPublisher">
      <odom_frame>world</odom_frame>
      <robot_base_frame>base_link</robot_base_frame>
      <odom_topic>/marty/truth</odom_topic>
      <odom_publish_frequency>20</odom_publish_frequency>
      <dimensions>3</dimensions>
    </plugin>
  </model>
</sdf>
"""
    out = REPO / "models" / "marty" / "model.sdf"
    out.write_text(sdf)
    print("wrote", out)


if __name__ == "__main__":
    main()
