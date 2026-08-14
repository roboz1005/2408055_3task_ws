"""
Gazebo-free MoveIt 2 demo for arm_sim: RViz + move_group + a real
controller_manager backed by mock_components/GenericSystem (instead of
gz_ros2_control). Useful for quickly checking planning groups, IK, and
the pick-and-place motion sequence without paying the Gazebo startup
cost, and for pure-CI environments with no GPU at all.

    ros2 launch arm_sim_moveit_config demo.launch.py
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import ExecuteProcess
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def _build_moveit_config():
    arm_sim_share = get_package_share_directory("arm_sim")
    xacro_path = os.path.join(arm_sim_share, "urdf", "arm_sim.urdf.xacro")

    return (
        MoveItConfigsBuilder("arm_sim", package_name="arm_sim_moveit_config")
        .robot_description(file_path=xacro_path, mappings={"use_gazebo": "false"})
        .robot_description_semantic(file_path="config/arm_sim.srdf")
        .robot_description_kinematics(file_path="config/kinematics.yaml")
        .joint_limits(file_path="config/joint_limits.yaml")
        .trajectory_execution(file_path="config/moveit_controllers.yaml")
        .planning_scene_monitor(
            publish_robot_description=True,
            publish_robot_description_semantic=True,
            publish_planning_scene=True,
        )
        .planning_pipelines(pipelines=["ompl"])
        .to_moveit_configs()
    )


def generate_launch_description():
    arm_sim_share = get_package_share_directory("arm_sim")
    moveit_config_share = get_package_share_directory("arm_sim_moveit_config")
    controllers_yaml = os.path.join(arm_sim_share, "config", "ros2_controllers.yaml")

    moveit_config = _build_moveit_config()

    # NOTE: no static_transform_publisher needed here either -- the
    # xacro's real "world" link + fixed joint to base_link means
    # robot_state_publisher publishes world -> base_link itself.

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="screen",
        parameters=[moveit_config.robot_description],
    )

    controller_manager = Node(
        package="controller_manager",
        executable="ros2_control_node",
        parameters=[moveit_config.robot_description, controllers_yaml],
        output="screen",
    )

    joint_state_broadcaster_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_state_broadcaster"],
    )

    arm_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["arm_controller"],
    )

    gripper_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["gripper_controller"],
    )

    move_group_node = Node(
        package="moveit_ros_move_group",
        executable="move_group",
        output="screen",
        parameters=[
            moveit_config.to_dict(),
            {"start_state_max_bounds_error": 0.05},
        ],
    )

    rviz_config = os.path.join(moveit_config_share, "rviz", "moveit.rviz")
    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        output="log",
        arguments=["-d", rviz_config],
        parameters=[
            moveit_config.robot_description,
            moveit_config.robot_description_semantic,
            moveit_config.robot_description_kinematics,
            moveit_config.planning_pipelines,
        ],
    )

    return LaunchDescription([
        robot_state_publisher,
        controller_manager,
        joint_state_broadcaster_spawner,
        arm_controller_spawner,
        gripper_controller_spawner,
        move_group_node,
        rviz_node,
    ])