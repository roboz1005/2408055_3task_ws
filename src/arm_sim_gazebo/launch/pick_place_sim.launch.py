"""
Full Task 3 bringup: Gazebo Harmonic (world + robot + physics), the
ros2_control controllers, MoveIt 2's move_group, and RViz with the
MotionPlanning panel.

    ros2 launch arm_sim_gazebo pick_place_sim.launch.py

Once everything is up (watch the log for "You can start planning now!"
from move_group), run the pick-and-place demo in a second terminal:

    ros2 run arm_sim_pick_place pick_place_node
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def _build_moveit_config():
    arm_sim_share = get_package_share_directory("arm_sim")
    xacro_path = os.path.join(arm_sim_share, "urdf", "arm_sim.urdf.xacro")
    controllers_config = os.path.join(arm_sim_share, "config", "ros2_controllers.yaml")

    return (
        MoveItConfigsBuilder("arm_sim", package_name="arm_sim_moveit_config")
        .robot_description(
            file_path=xacro_path,
            mappings={"use_gazebo": "true", "controllers_config": controllers_config},
        )
        .robot_description_semantic(file_path="config/arm_sim.srdf")
        .robot_description_kinematics(file_path="config/kinematics.yaml")
        .joint_limits(file_path="config/joint_limits.yaml")
        .trajectory_execution(file_path="config/moveit_controllers.yaml")
        .planning_pipelines(pipelines=["ompl"])
        .to_moveit_configs()
    )


def generate_launch_description():
    gazebo_share = get_package_share_directory("arm_sim_gazebo")
    moveit_config_share = get_package_share_directory("arm_sim_moveit_config")
    moveit_config = _build_moveit_config()

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(gazebo_share, "launch", "gazebo.launch.py")
        )
    )

    spawn_robot = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(gazebo_share, "launch", "spawn_robot.launch.py")
        )
    )

    controllers = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(gazebo_share, "launch", "controllers.launch.py")
        )
    )

    move_group = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(moveit_config_share, "launch", "move_group.launch.py")
        )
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
            {"use_sim_time": True},
        ],
    )

    return LaunchDescription([
        gazebo,
        spawn_robot,
        controllers,
        # Give move_group + RViz a head start delay so they come up after
        # the robot/controllers exist and /robot_description is stable.
        TimerAction(period=7.0, actions=[move_group]),
        TimerAction(period=9.0, actions=[rviz_node]),
    ])
