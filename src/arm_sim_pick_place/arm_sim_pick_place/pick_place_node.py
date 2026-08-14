"""
Runs pick_place_node with the full MoveIt config (robot_description,
SRDF, kinematics, planning pipelines) loaded as parameters on its own
node -- MoveItPy does NOT inherit parameters from move_group's node,
it needs its own complete set, which is why `ros2 run
arm_sim_pick_place pick_place_node` on its own fails with
"Failed to load planning pipelines from parameter server".

Run move_group (e.g. via arm_sim_gazebo/pick_place_sim.launch.py or
arm_sim_moveit_config/demo.launch.py) first, THEN:

    ros2 launch arm_sim_pick_place pick_place.launch.py
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    arm_sim_share = get_package_share_directory("arm_sim")
    moveit_config_share = get_package_share_directory("arm_sim_moveit_config")
    xacro_path = os.path.join(arm_sim_share, "urdf", "arm_sim.urdf.xacro")
    controllers_config = os.path.join(arm_sim_share, "config", "ros2_controllers.yaml")
    moveit_cpp_yaml = os.path.join(moveit_config_share, "config", "moveit_cpp.yaml")

    moveit_config = (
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
        .moveit_cpp(file_path=moveit_cpp_yaml)
        .to_moveit_configs()
    )

    pick_place_node = Node(
        package="arm_sim_pick_place",
        executable="pick_place_node",
        output="screen",
        parameters=[
            moveit_config.to_dict(),
            moveit_config.moveit_cpp,  # safety net in case to_dict() doesn't merge this field
            {"use_sim_time": True},
            {"start_state_max_bounds_error": 0.05},
        ],
    )

    return LaunchDescription([pick_place_node])