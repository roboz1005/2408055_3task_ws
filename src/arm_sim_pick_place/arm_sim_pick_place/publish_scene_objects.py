#!/usr/bin/env python3
"""
Manual-pick-place scene setup: publishes pick_object and drop_zone as
CollisionObjects on the /collision_object topic that move_group's
planning_scene_monitor listens on. No MoveItPy, no planning pipelines
-- just a plain ROS 2 publisher, so it works as soon as move_group
(demo.launch.py or pick_place_sim.launch.py) is up.

    ros2 run arm_sim_pick_place publish_scene_objects
"""
import time

import rclpy
from rclpy.node import Node
from moveit_msgs.msg import CollisionObject

from arm_sim_pick_place import scene_setup


def main():
    rclpy.init()
    node = Node("publish_scene_objects")
    pub = node.create_publisher(CollisionObject, "/collision_object", 10)

    # Give discovery a moment to find move_group's subscriber before we
    # publish, or the message can be sent into the void.
    time.sleep(1.0)

    collision_objects = scene_setup.build_collision_objects()
    for name in ("pick_object", "drop_zone"):
        obj = collision_objects[name]
        # publish a few times -- topic pub/sub isn't guaranteed to have
        # fully connected on the very first message
        for _ in range(3):
            pub.publish(obj)
            time.sleep(0.3)
        node.get_logger().info(f"Published '{name}' to /collision_object")

    time.sleep(0.5)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()