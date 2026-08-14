"""
Starts the MoveIt 2 move_group node for arm_sim.

Intended to be included from arm_sim_gazebo/launch/pick_place_sim.launch.py
(robot_description is built with use_gazebo:=true so ros2_control talks to
gz_ros2_control). For a Gazebo-free planning demo see demo.launch.py in
this package instead.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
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
        .planning_scene_monitor(
            publish_robot_description=True,
            publish_robot_description_semantic=True,
            publish_planning_scene=True,
        )
        .planning_pipelines(pipelines=["ompl"])
        .to_moveit_configs()
    )


def generate_launch_description():
    use_sim_time = LaunchConfiguration("use_sim_time")
    use_sim_time_arg = DeclareLaunchArgument("use_sim_time", default_value="true")

    moveit_config = _build_moveit_config()

    move_group_node = Node(
        package="moveit_ros_move_group",
        executable="move_group",
        output="screen",
        parameters=[
            moveit_config.to_dict(),
            {"use_sim_time": use_sim_time},
            # CheckStartStateBounds reads this as a plain top-level
            # param, NOT nested under "ompl." -- setting it inside
            # ompl_planning.yaml (which gets namespaced) silently had
            # no effect. This gives real (not just float-noise) sag at
            # a joint limit some slack instead of hard-failing
            # planning immediately.
            {"start_state_max_bounds_error": 0.05},
            {"publish_robot_description_semantic": True},
        ],
    )

    return LaunchDescription([
        use_sim_time_arg,
        move_group_node,
    ])