import os

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    arm_sim_share = get_package_share_directory("arm_sim")
    xacro_path = os.path.join(arm_sim_share, "urdf", "arm_sim.urdf.xacro")
    controllers_config = os.path.join(arm_sim_share, "config", "ros2_controllers.yaml")

    doc = xacro.process_file(
        xacro_path,
        mappings={"use_gazebo": "true", "controllers_config": controllers_config},
    )
    robot_description = {"robot_description": doc.toxml()}

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="screen",
        parameters=[robot_description, {"use_sim_time": True}],
    )

    # NOTE: no separate static_transform_publisher for world -> base_link
    # anymore. The xacro now has a real "world" link + fixed joint to
    # base_link, so robot_state_publisher publishes that transform
    # itself (from the URDF kinematic tree); a second publisher of the
    # same transform would just fight it (TF "multiple authorities"
    # warnings). base_link is spawned at the Gazebo world origin, which
    # is exactly where config/objects.yaml's poses are expressed.

    spawn_entity = Node(
        package="ros_gz_sim",
        executable="create",
        arguments=[
            "-topic", "robot_description",
            "-name", "arm_sim",
            "-x", "0", "-y", "0", "-z", "0",
        ],
        output="screen",
    )

    return LaunchDescription([
        robot_state_publisher,
        spawn_entity,
    ])