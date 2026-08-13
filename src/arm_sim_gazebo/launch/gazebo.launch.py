import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, AppendEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    ros_gz_sim_share = get_package_share_directory("ros_gz_sim")
    world_path = os.path.join(
        get_package_share_directory("arm_sim_gazebo"), "worlds", "pick_place.world"
    )

    # Gazebo resolves "model://arm_sim/meshes/..." by searching this path
    # for a folder literally named "arm_sim" -- that's install/arm_sim/share.
    arm_sim_share = get_package_share_directory("arm_sim")
    resource_path_env = AppendEnvironmentVariable(
        name="GZ_SIM_RESOURCE_PATH",
        value=os.path.dirname(arm_sim_share),
    )

    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ros_gz_sim_share, "launch", "gz_sim.launch.py")
        ),
        launch_arguments={"gz_args": f"-r {world_path}"}.items(),
    )

    clock_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        arguments=["/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock"],
        output="screen",
    )

    return LaunchDescription([
        resource_path_env,   # <-- must come before gz_sim in the list
        gz_sim,
        clock_bridge,
    ])