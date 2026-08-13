"""
Standalone RViz display of arm_sim (no Gazebo, no MoveIt).

Kept for quick sanity-checks of the URDF/xacro and meshes, in the same
spirit as the original display.launch.py this workspace shipped with.
For the full pick-and-place simulation use:
    ros2 launch arm_sim_gazebo pick_place_sim.launch.py
"""
import os

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    arm_description_dir = get_package_share_directory("arm_sim")

    model_arg = DeclareLaunchArgument(
        name="model",
        default_value=os.path.join(arm_description_dir, "urdf", "arm_sim.urdf.xacro"),
        description="Absolute path to robot urdf/xacro file",
    )

    def get_robot_description():
        xacro_file = os.path.join(arm_description_dir, "urdf", "arm_sim.urdf.xacro")
        # use_gazebo:=false -> ros2_control uses mock_components/GenericSystem
        # instead of gz_ros2_control, since no Gazebo instance is running here.
        doc = xacro.process_file(xacro_file, mappings={"use_gazebo": "false"})
        return doc.toxml()

    robot_state_publisher_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[{"robot_description": get_robot_description()}],
    )

    joint_state_publisher_gui_node = Node(
        package="joint_state_publisher_gui",
        executable="joint_state_publisher_gui",
    )

    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="screen",
        arguments=["-d", os.path.join(arm_description_dir, "rviz", "display.rviz")],
    )

    return LaunchDescription([
        model_arg,
        joint_state_publisher_gui_node,
        robot_state_publisher_node,
        rviz_node,
    ])
