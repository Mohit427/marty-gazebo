"""One command: Gazebo (Marty in the SAUVC pool) + the bridges + pecka_tvmc.

    source ~/sim/env.sh
    ros2 launch ~/AUV/marty-gazebo/launch/pool.launch.py                  # window + cameras
    ros2 launch ~/AUV/marty-gazebo/launch/pool.launch.py gui:=false       # no window
    ros2 launch ~/AUV/marty-gazebo/launch/pool.launch.py gui:=false nvidia:=false cameras:=front    # light mode, no NVIDIA

  gui      true | false   the Gazebo window                          (default true)
  cameras  both | front | none   which camera pictures to send to ROS (default both)
  nvidia   true | false   false = draw on the CPU, for PCs without NVIDIA    (default true)
  water    clear | murky | none   how the water looks to the front camera     (default clear)
  pecka    true | false   start pecka_tvmc as well                   (default true)

Then start a mission in another terminal.
"""
import os
from pathlib import Path

from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, SetEnvironmentVariable,
                            Shutdown, TimerAction)
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

REPO = Path(__file__).resolve().parent.parent
WORLD = str(REPO / "worlds" / "pool.sdf")
MOTORS = ["lb", "lf", "rb", "rf", "tl", "tr", "tb"]


def generate_launch_description():
    gui, cameras, nvidia, pecka, water = (
        LaunchConfiguration(n) for n in ("gui", "cameras", "nvidia", "pecka", "water"))
    use_cpu = UnlessCondition(nvidia)
    models = str(REPO / "models") + ":" + os.environ.get("IGN_GAZEBO_RESOURCE_PATH", "")

    def gazebo(extra, condition):
        return ExecuteProcess(cmd=["ign", "gazebo", "-r", *extra, WORLD], name="gazebo", output="screen",
                              condition=condition, on_exit=Shutdown())

    # "[" means Gazebo -> ROS, "]" means ROS -> Gazebo
    data_bridge = Node(
        package="ros_gz_bridge", executable="parameter_bridge", name="data_bridge", output="screen",
        arguments=["/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock",
                   "/marty/imu@sensor_msgs/msg/Imu[ignition.msgs.IMU",
                   "/marty/truth@nav_msgs/msg/Odometry[ignition.msgs.Odometry",
                   *[f"/model/marty/joint/{m}/cmd_thrust@std_msgs/msg/Float64]ignition.msgs.Double" for m in MOTORS]])
    # Gazebo only draws a camera when somebody listens, so without these nodes the cameras cost nothing
    def camera_bridge(name, condition, topics, remaps):
        return Node(package="ros_gz_bridge", executable="parameter_bridge", name=name, output="screen",
                    condition=IfCondition(PythonExpression(condition)),
                    arguments=[f"{t}@sensor_msgs/msg/{kind}[ignition.msgs.{kind}" for t, kind in topics.items()],
                    remappings=list(remaps.items()))

    front_on = ["'", cameras, "' != 'none' and '", water, "' "]
    front, info = {"/marty/front/image": "Image"}, {"/marty/front/camera_info": "CameraInfo"}
    info_name = {"/marty/front/camera_info": "/oak/rgb/camera_info"}
    down = "/emulation/camera/down"

    def ask_window(service, kind, text):
        return ExecuteProcess(cmd=["ign", "service", "-s", service, "--reqtype", f"ignition.msgs.{kind}", "--reptype",
                                   "ignition.msgs.Boolean", "--timeout", "3000", "--req", text], output="log")

    return LaunchDescription([
        DeclareLaunchArgument("gui", default_value="true"),
        DeclareLaunchArgument("cameras", default_value="both", choices=["both", "front", "none"]),
        DeclareLaunchArgument("nvidia", default_value="true"),
        DeclareLaunchArgument("pecka", default_value="true"),
        DeclareLaunchArgument("water", default_value="clear", choices=["clear", "murky", "none"]),
        SetEnvironmentVariable("IGN_GAZEBO_RESOURCE_PATH", models),
        SetEnvironmentVariable("LIBGL_ALWAYS_SOFTWARE", "1", condition=use_cpu),
        SetEnvironmentVariable("__GLX_VENDOR_LIBRARY_NAME", "mesa", condition=use_cpu),
        gazebo(["--gui-config", str(REPO / "config" / "gui.config")], IfCondition(gui)),
        gazebo(["-s"], UnlessCondition(gui)),
        data_bridge,
        # Front camera: straight to ROS without water, or colour + distance through the water filter
        camera_bridge("front_camera_bridge", front_on + ["== 'none'"], {**front, **info},
                      {"/marty/front/image": "/oak/rgb/image_raw", **info_name}),
        camera_bridge("front_camera_bridge", front_on + ["!= 'none'"],
                      {**front, "/marty/front/depth_image": "Image", **info}, info_name),
        ExecuteProcess(cmd=["python3", str(REPO / "vision" / "water_filter.py"), "--ros-args", "-p", ["water:=", water]],
                       name="water_filter", output="screen",
                       condition=IfCondition(PythonExpression(front_on + ["!= 'none'"]))),
        camera_bridge("down_camera_bridge", ["'", cameras, "' == 'both'"],
                      {"/marty/down/image": "Image", "/marty/down/camera_info": "CameraInfo"},
                      {"/marty/down/image": f"{down}/image_raw", "/marty/down/camera_info": f"{down}/camera_info"}),
        ExecuteProcess(cmd=["python3", str(REPO / "bridge" / "gz_bridge.py"), "--ros-args",
                            "--params-file", str(REPO / "config" / "bridge.yaml")], name="gz_bridge", output="screen"),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare("pecka_tvmc"), "launch", "pecka_tvmc.launch.py"])),
            condition=IfCondition(pecka)),
        # Make the window follow Marty once it is open
        TimerAction(period=8.0, condition=IfCondition(gui), actions=[
            ask_window("/gui/follow/offset", "Vector3d", "x: -1.8, y: 0.9, z: 0.8"),
            ask_window("/gui/follow", "StringMsg", 'data: "marty"')]),
    ])
