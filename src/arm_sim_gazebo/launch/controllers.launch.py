from launch import LaunchDescription
from launch.actions import TimerAction
from launch_ros.actions import Node


def generate_launch_description():
    joint_state_broadcaster_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_state_broadcaster"],
        output="screen",
    )

    arm_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["arm_controller"],
        output="screen",
    )

    gripper_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["gripper_controller"],
        output="screen",
    )

    # The gz_ros2_control plugin only creates its controller_manager once
    # the robot entity has finished loading inside Gazebo, so give spawn a
    # few seconds head start before asking it to activate controllers.
    return LaunchDescription([
        TimerAction(period=4.0, actions=[joint_state_broadcaster_spawner]),
        TimerAction(period=6.0, actions=[arm_controller_spawner]),
        TimerAction(period=6.5, actions=[gripper_controller_spawner]),
    ])
