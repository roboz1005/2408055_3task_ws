"""
Builds the MoveIt planning-scene CollisionObjects for Task 3 from
arm_sim_gazebo/config/objects.yaml, so the object/drop-zone/obstacle
geometry MoveIt reasons about always matches what is physically
spawned in the Gazebo world.
"""
import os

import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Pose
from moveit_msgs.msg import CollisionObject
from shape_msgs.msg import SolidPrimitive


def load_objects_config() -> dict:
    path = os.path.join(
        get_package_share_directory("arm_sim_gazebo"), "config", "objects.yaml"
    )
    with open(path, "r") as f:
        return yaml.safe_load(f)


def _pose_from_list(values):
    pose = Pose()
    pose.position.x, pose.position.y, pose.position.z = values[0:3]
    # roll/pitch/yaw are 0 for every object we define -> identity quaternion.
    pose.orientation.w = 1.0
    return pose


def _box_collision_object(name: str, frame_id: str, entry: dict) -> CollisionObject:
    obj = CollisionObject()
    obj.header.frame_id = frame_id
    obj.id = name

    primitive = SolidPrimitive()
    primitive.type = SolidPrimitive.BOX
    primitive.dimensions = list(entry["size"])

    obj.primitives.append(primitive)
    obj.primitive_poses.append(_pose_from_list(entry["pose"]))
    obj.operation = CollisionObject.ADD
    return obj


def build_collision_objects(frame_id: str = "world") -> dict:
    """Returns {"pick_object": CollisionObject, "drop_zone": ..., "obstacle": ...}."""
    cfg = load_objects_config()
    return {
        name: _box_collision_object(name, frame_id, cfg[name])
        for name in ("pick_object", "drop_zone", "obstacle")
    }


def get_offsets() -> dict:
    cfg = load_objects_config()
    return {
        "pregrasp_offset_z": cfg["pregrasp_offset_z"],
        "grasp_offset_z": cfg["grasp_offset_z"],
        "place_offset_z": cfg["place_offset_z"],
    }


def get_pose_xyz(cfg: dict, name: str):
    return cfg[name]["pose"][0:3]
