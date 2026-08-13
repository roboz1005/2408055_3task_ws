# Technical Report - Task 3: 6-DOF Robotic Arm Manipulation (MoveIt 2)

## 1. Robot & planning groups

The arm is `arm_sim` (`WakifRajin/urdf-library/arm_sim`), a 5-revolute-DOF
serial chain (`base_joint`, `shoulder_joint`, `elbow_joint`,
`wrist_joint`, `roller_joint`) driving a parallel two-finger gripper
(`gripper_joint1` actuated, `gripper_joint2` a `<mimic>` of it). The
CAD source labels the gripper joint "Axis6", so the vendor calls it a
6-axis assembly even though the gripper only contributes one DOF.

Two SRDF planning groups are defined:

* **`arm`** - chain `base_link -> tcp_link` (5 DOF). `tcp_link` is a
  fixed frame added to the URDF, offset from `link6` toward the
  fingertips, used as the IK tip / end-effector link.
* **`gripper`** - single joint `gripper_joint1`, with named states
  `open` (`0.05`, the joint's upper limit) and `closed` (`0.0`, the
  lower limit).

`arm` has one named state, `home` (a neutral, collision-free elbow-up
pose). The kinematics solver is `KDLKinematicsPlugin` (numerical IK;
no analytic solver was derived for this chain). The planning pipeline
is OMPL with `RRTConnect` as the default planner.

## 2. Poses

All poses are expressed in the fixed `world` frame (`virtual_joint`,
`world -> base_link`, identity transform - the robot is spawned at the
Gazebo world origin). Object/drop-zone/obstacle geometry lives in one
file, `arm_sim_gazebo/config/objects.yaml`, so the Gazebo world and the
MoveIt planning scene never drift apart:

| Object | Shape | Size (m) | Pose x,y,z (m) |
|---|---|---|---|
| `pick_object` | box | 0.04 x 0.04 x 0.04 | 0.35, 0.20, 0.02 |
| `drop_zone` | box (thin pad) | 0.12 x 0.12 x 0.005 | 0.30, -0.25, 0.0025 |
| `obstacle` | box | 0.05 x 0.35 x 0.30 | 0.30, -0.02, 0.15 |

Motion-sequence waypoints (all through the `arm` group, IK tip
`tcp_link`, identity orientation) are derived from those poses plus
two offsets: `pregrasp_offset_z = 0.15 m` and `grasp_offset_z = 0.025
m`. Pre-grasp is `pick_object.xyz + (0,0,0.15)`; grasp descends to
`pick_object.xyz + (0,0,0.025)`; the analogous pair is used over
`drop_zone` for placing. The obstacle sits between the two regions at
transit height, so the retreat-to-place transit is the plan that must
route around it.

## 3. Motion sequence & bonuses implemented

1. **Pre-grasp -> Grasp -> Place**, exactly as specified: align above
   the object, descend and close the gripper, move to the drop zone
   and open the gripper. Implemented identically whether driven by
   hand from RViz's MotionPlanning panel or by the bonus script.
2. **Bonus 1 - Python automation.** `arm_sim_pick_place/pick_place_node.py`
   uses `moveit_py` (`MoveItPy`, `PlanningComponent.plan()` /
   `MoveItPy.execute()`) to run the entire sequence, including the
   `home` start pose and gripper open/close, with per-stage logging.
3. **Bonus 2 - Object attachment.** Immediately after the grasp
   descent + gripper-close, the node opens a
   `PlanningSceneMonitor.read_write()` context and calls
   `RobotState.attach_object("pick_object", "tcp_link", ["link7",
   "link8"])`, so MoveIt's own collision checking (and RViz's display)
   treats the cube as rigidly attached to the gripper for every
   subsequent plan; it is detached the same way right after the place
   stage opens the gripper.
4. **Bonus 3 - Obstacle-aware planning.** The `obstacle` collision box
   is deliberately added to the scene only after grasp+retreat, so the
   transit-to-drop-zone plan is the one OMPL has to solve with the
   obstacle present. The node logs this transition explicitly and
   surfaces a clear failure message (pointing at planner time /
   obstacle placement) if that specific plan fails, since it's the
   step meant to demonstrate collision awareness for grading.

## 4. Debug cases

This implementation was authored without access to a live ROS 2 /
Gazebo Harmonic / MoveIt 2 runtime, so it should be treated as a
complete, structurally-correct starting point rather than a
pre-verified one. The concrete, most-likely-first debugging steps
(expanded further in `README.md`):

* **IK/reachability of the chosen poses** - `config/objects.yaml`'s
  numbers were picked by inspection of link offsets, not solved via
  IK ahead of time. If `arm.plan()` fails for the pre-grasp or place
  poses, pull the object/drop-zone poses closer to the base first.
* **`tcp_link` offset accuracy** - the `0.15 m` fingertip offset is
  estimated from mesh dimensions in the CAD export, not measured; use
  `ros2 run tf2_ros tf2_echo world tcp_link` at a few joint
  configurations to refine it (and the grasp orientation, currently
  left as identity) empirically.
* **Controller-spawn race under Gazebo** - `gz_ros2_control`'s
  `controller_manager` only exists once the entity finishes loading;
  the fixed `TimerAction` delays in `controllers.launch.py` may need
  lengthening on a slower/more loaded machine before assuming a real
  failure.
* **`moveit_py` API drift** - the attach/detach helper functions try
  the currently-documented method names and log (rather than crash)
  on an `AttributeError`, since exact `moveit_py` Python-binding method
  names have moved between MoveIt 2 releases.
