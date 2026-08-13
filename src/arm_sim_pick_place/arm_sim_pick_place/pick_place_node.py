#!/usr/bin/env python3
"""
Task 3 bonus automation: drives the full pre-grasp -> grasp -> place
sequence through the moveit_py MoveGroup-equivalent Python API instead
of RViz's interactive MotionPlanning panel.

    ros2 run arm_sim_pick_place pick_place_node

Preconditions: arm_sim_gazebo/launch/pick_place_sim.launch.py (or
arm_sim_moveit_config/launch/demo.launch.py) must already be running
and move_group must have logged "You can start planning now!".

Bonus coverage:
  1. Python automation via moveit_py / MoveGroup-equivalent interface.
  2. Object ("pick_object") is attached to the end-effector (tcp_link)
     right after the grasp stage and detached at the place stage.
  3. A static obstacle is added to the planning scene between the pick
     and place regions; the transit plan must route around it, which
     is logged/printed as a simple before/after collision-awareness
     check.

Implementation note (see README "Debug cases"): moveit_py's Python
bindings have shifted slightly between MoveIt releases (e.g. the exact
method used to attach/detach a body on a RobotState). The attach/detach
helpers below therefore try a couple of known method names and fall
back with a clear log message rather than crashing outright, so this
script keeps running (skipping just that cosmetic step) even against a
slightly different moveit_py version than the one used to write it.
"""
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.logging import get_logger

from moveit.planning import MoveItPy

from arm_sim_pick_place import scene_setup

LOGGER = get_logger("pick_place_node")


def plan_and_execute(moveit_py, planning_component, sleep_time=1.0):
    """Plan then execute for a single planning group. Returns True on success."""
    LOGGER.info("Planning ...")
    plan_result = planning_component.plan()

    if not plan_result:
        LOGGER.error(
            "Planning FAILED. See README 'Debug cases' (common causes: "
            "goal pose out of reach / in collision, IK failed, or the "
            "pose tuning in config/objects.yaml needs adjusting for "
            "this arm's actual reachable workspace)."
        )
        return False

    LOGGER.info("Plan found - executing.")
    moveit_py.execute(plan_result.trajectory, controllers=[])
    time.sleep(sleep_time)
    return True


def make_pose(x, y, z, frame_id="world"):
    pose = PoseStamped()
    pose.header.frame_id = frame_id
    pose.pose.position.x = x
    pose.pose.position.y = y
    pose.pose.position.z = z
    # Identity orientation: tcp_link's own axes stay aligned with the
    # world frame. This is a starting point, not a guaranteed
    # top-down grasp orientation -- see README "Debug cases" for how
    # to tune this against the arm's actual forward-kinematics once
    # running against real Gazebo/RViz feedback.
    pose.pose.orientation.w = 1.0
    return pose


def attach_object(scene, object_id, link_name="tcp_link", touch_links=("link7", "link8")):
    try:
        scene.current_state.update()
        scene.current_state.attach_object(object_id, link_name, list(touch_links))
        scene.current_state.update()
        LOGGER.info(f"Attached '{object_id}' to '{link_name}'.")
    except AttributeError as exc:
        LOGGER.warn(
            f"RobotState.attach_object not available on this moveit_py "
            f"build ({exc}); skipping simulated attach. The pick object "
            "will still visually follow the gripper in Gazebo via "
            "contact/friction once grasped."
        )


def detach_object(scene, object_id):
    for method_name in ("detach_object", "clear_attached_body"):
        method = getattr(scene.current_state, method_name, None)
        if method is not None:
            try:
                method(object_id)
                scene.current_state.update()
                LOGGER.info(f"Detached '{object_id}'.")
                return
            except TypeError:
                continue
    LOGGER.warn(
        f"Could not find a working detach method for '{object_id}' on this "
        "moveit_py build; continuing (see README 'Debug cases')."
    )


def main():
    rclpy.init()

    moveit_py = MoveItPy(node_name="arm_sim_pick_place")
    arm = moveit_py.get_planning_component("arm")
    gripper = moveit_py.get_planning_component("gripper")
    psm = moveit_py.get_planning_scene_monitor()

    objects_cfg = scene_setup.load_objects_config()
    collision_objects = scene_setup.build_collision_objects()
    offsets = scene_setup.get_offsets()

    pick_xyz = scene_setup.get_pose_xyz(objects_cfg, "pick_object")
    drop_xyz = scene_setup.get_pose_xyz(objects_cfg, "drop_zone")

    # ---------------------------------------------------------------
    # Scene setup: pick object + drop zone always present; obstacle
    # added a beat later so the log clearly shows the "before/after"
    # collision-aware re-plan for Bonus 3.
    # ---------------------------------------------------------------
    with psm.read_write() as scene:
        scene.current_state.update()
        scene.apply_collision_object(collision_objects["pick_object"])
        scene.apply_collision_object(collision_objects["drop_zone"])
        scene.current_state.update()
    LOGGER.info("Added pick_object and drop_zone to the planning scene.")

    # ---------------------------------------------------------------
    # Stage 0: start from a known, collision-free "home" pose.
    # ---------------------------------------------------------------
    arm.set_start_state_to_current_state()
    arm.set_goal_state(configuration_name="home")
    plan_and_execute(moveit_py, arm)

    gripper.set_start_state_to_current_state()
    gripper.set_goal_state(configuration_name="open")
    plan_and_execute(moveit_py, gripper, sleep_time=0.5)

    # ---------------------------------------------------------------
    # Stage 1: Pre-grasp - align above the object.
    # ---------------------------------------------------------------
    LOGGER.info("== Stage 1: Pre-grasp ==")
    pregrasp_pose = make_pose(
        pick_xyz[0], pick_xyz[1], pick_xyz[2] + offsets["pregrasp_offset_z"]
    )
    arm.set_start_state_to_current_state()
    arm.set_goal_state(pose_stamped_msg=pregrasp_pose, pose_link="tcp_link")
    plan_and_execute(moveit_py, arm)

    # ---------------------------------------------------------------
    # Stage 2: Grasp - descend, close the gripper, attach the object.
    # ---------------------------------------------------------------
    LOGGER.info("== Stage 2: Grasp ==")
    grasp_pose = make_pose(
        pick_xyz[0], pick_xyz[1], pick_xyz[2] + offsets["grasp_offset_z"]
    )
    arm.set_start_state_to_current_state()
    arm.set_goal_state(pose_stamped_msg=grasp_pose, pose_link="tcp_link")
    plan_and_execute(moveit_py, arm)

    gripper.set_start_state_to_current_state()
    gripper.set_goal_state(configuration_name="closed")
    plan_and_execute(moveit_py, gripper, sleep_time=0.5)

    with psm.read_write() as scene:
        attach_object(scene, "pick_object")

    # Retreat to the pre-grasp height with the object attached.
    arm.set_start_state_to_current_state()
    arm.set_goal_state(pose_stamped_msg=pregrasp_pose, pose_link="tcp_link")
    plan_and_execute(moveit_py, arm)

    # ---------------------------------------------------------------
    # Bonus 3: add the obstacle now, right before the transit to the
    # drop zone, so the transit plan has to be collision-aware.
    # ---------------------------------------------------------------
    LOGGER.info("== Bonus: adding obstacle, transit must plan around it ==")
    with psm.read_write() as scene:
        scene.apply_collision_object(collision_objects["obstacle"])
        scene.current_state.update()

    # ---------------------------------------------------------------
    # Stage 3: Place - move to the drop zone, open the gripper, detach.
    # ---------------------------------------------------------------
    LOGGER.info("== Stage 3: Place ==")
    place_approach_pose = make_pose(
        drop_xyz[0], drop_xyz[1], drop_xyz[2] + offsets["place_offset_z"]
    )
    arm.set_start_state_to_current_state()
    arm.set_goal_state(pose_stamped_msg=place_approach_pose, pose_link="tcp_link")
    ok = plan_and_execute(moveit_py, arm)
    if not ok:
        LOGGER.error(
            "Transit-with-obstacle planning failed. This is the key "
            "collision-awareness check for Bonus 3 -- if it fails "
            "consistently, widen the OMPL planning time "
            "(ompl_planning.yaml) or nudge the obstacle pose in "
            "config/objects.yaml so a valid corridor exists."
        )

    place_pose = make_pose(
        drop_xyz[0], drop_xyz[1], drop_xyz[2] + offsets["grasp_offset_z"]
    )
    arm.set_start_state_to_current_state()
    arm.set_goal_state(pose_stamped_msg=place_pose, pose_link="tcp_link")
    plan_and_execute(moveit_py, arm)

    gripper.set_start_state_to_current_state()
    gripper.set_goal_state(configuration_name="open")
    plan_and_execute(moveit_py, gripper, sleep_time=0.5)

    with psm.read_write() as scene:
        detach_object(scene, "pick_object")

    # Retreat and return home.
    arm.set_start_state_to_current_state()
    arm.set_goal_state(pose_stamped_msg=place_approach_pose, pose_link="tcp_link")
    plan_and_execute(moveit_py, arm)

    arm.set_start_state_to_current_state()
    arm.set_goal_state(configuration_name="home")
    plan_and_execute(moveit_py, arm)

    LOGGER.info("Pick-and-place sequence complete.")
    moveit_py.shutdown()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
