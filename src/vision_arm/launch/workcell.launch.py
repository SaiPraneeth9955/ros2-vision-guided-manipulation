"""Start the simulated workcell and its ROS graph."""

from pathlib import Path
from tempfile import TemporaryDirectory
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnShutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import xacro
import yaml


def setup(context):
    share = Path(get_package_share_directory("vision_arm"))

    def option(name):
        return LaunchConfiguration(name).perform(context)

    def enabled(name):
        return option(name).lower() == "true"

    x, y = float(option("cube_x")), float(option("cube_y"))
    if not 0.225 <= x <= 0.705 or not -0.34 <= y <= 0.34:
        raise ValueError("Cube coordinates must lie on the work surface")
    obstacle = enabled("obstacle")
    world = ET.parse(share / "worlds" / "workcell.sdf")
    cell = world.find("world")
    cell.find("model[@name='target_cube']/pose").text = f"{x} {y} .296 0 0 0"
    if obstacle:
        cell.append(ET.fromstring("""
        <model name="obstacle">
          <static>true</static><pose>.43 .025 .34 0 0 0</pose>
          <link name="link">
            <collision name="post"><geometry><box><size>.07 .09 .14</size></box></geometry></collision>
            <visual name="post_visual"><geometry><box><size>.07 .09 .14</size></box></geometry>
              <material><diffuse>.19 .36 .76 1</diffuse></material>
            </visual>
          </link>
        </model>"""))
    temporary = TemporaryDirectory(prefix="vision-workcell-")
    file = Path(temporary.name) / "workcell.sdf"
    world.write(file, encoding="utf-8", xml_declaration=True)

    def cleanup(_context):
        temporary.cleanup()

    def ros_node(package, executable, **kwargs):
        return Node(package=package, executable=executable, output="screen", **kwargs)

    robot = {"robot_description": xacro.process_file(
        str(share / "description" / "arm.urdf.xacro"),
        mappings={"controllers": str(share / "config" / "controllers.yaml")},
    ).toxml()}
    sim = {"use_sim_time": True}
    semantic = {"robot_description_semantic": (share / "config" / "arm.srdf").read_text()}
    moveit = yaml.safe_load((share / "config" / "moveit.yaml").read_text())
    server_args = (["-s", "--headless-rendering"] if enabled("headless")
                   else ["--gui-config", str(share / "config" / "gazebo.gui.config")])
    actions = [
        RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=cleanup)])),
        ExecuteProcess(cmd=["gz", "sim", "-r", "-v", "3", *server_args, str(file)], output="screen"),
        ros_node("robot_state_publisher", "robot_state_publisher", parameters=[robot, sim]),
        ros_node("ros_gz_bridge", "parameter_bridge", parameters=[{
            "config_file": str(share / "config" / "bridge.yaml"),
            "override_frame_id": "camera_optical_frame",
        }]),
        ros_node("ros_gz_sim", "create", arguments=[
            "-world", "workcell", "-name", "vision_arm", "-topic", "robot_description",
        ], parameters=[sim]),
        ros_node("tf2_ros", "static_transform_publisher", arguments=[
            "--x", "0.48", "--z", "1.18", "--pitch", "1.5707963267948966",
            "--frame-id", "base_link", "--child-frame-id", "camera_link",
        ]),
        ros_node("tf2_ros", "static_transform_publisher", arguments=[
            "--roll", "-1.5707963267948966", "--yaw", "-1.5707963267948966",
            "--frame-id", "camera_link", "--child-frame-id", "camera_optical_frame",
        ]),
        ros_node("moveit_ros_move_group", "move_group", parameters=[sim, robot, semantic, moveit]),
    ]
    for name in ("joint_state_broadcaster", "arm_controller", "finger_controller"):
        actions.append(ros_node("controller_manager", "spawner", arguments=[
            name, "--controller-manager-timeout", "90",
        ]))
    if enabled("perception"):
        actions.append(ros_node("vision_arm", "localize", parameters=[sim]))
    actions.append(ros_node("vision_arm", "manipulate", parameters=[
        sim, robot, semantic, {"robot_description_kinematics": moveit["robot_description_kinematics"]},
        {"auto_start": enabled("auto_start"), "obstacle": obstacle},
    ]))
    if enabled("rviz"):
        actions.append(ros_node("rviz2", "rviz2", arguments=["-d", str(share / "config" / "workcell.rviz")],
                                parameters=[sim, robot, semantic, {
                                    "robot_description_kinematics": moveit["robot_description_kinematics"],
                                }]))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("headless", default_value="true"),
        DeclareLaunchArgument("rviz", default_value="false"),
        DeclareLaunchArgument("auto_start", default_value="false"),
        DeclareLaunchArgument("perception", default_value="true"),
        DeclareLaunchArgument("obstacle", default_value="false"),
        DeclareLaunchArgument("cube_x", default_value="0.46"),
        DeclareLaunchArgument("cube_y", default_value="-0.16"),
        OpaqueFunction(function=setup),
    ])
