# Task 3 - 6-DOF Robotic Arm Manipulation (MoveIt 2)

ROS 2 **Jazzy** + Gazebo **Harmonic** + **MoveIt 2**, built around the
`arm_sim` URDF from `WakifRajin/urdf-library` (`arm_sim` folder). The
GUI (Gazebo + RViz) is hosted the same way as Task 1: a virtual
display + noVNC stack inside the container, browsable at
**http://localhost:6080/vnc.html** with no host X server, `xhost`, or
GPU passthrough required.

## Packages in this workspace

| Package | Type | What it does |
|---|---|---|
| `arm_sim` | ament_cmake | Robot description: meshes, `urdf/arm_sim.urdf.xacro` (geometry + `tcp_link` + `ros2_control` + `gz_ros2_control` gazebo plugin), the shared `config/ros2_controllers.yaml`, and a standalone `display.launch.py` for a quick RViz-only sanity check. |
| `arm_sim_moveit_config` | ament_cmake | Hand-written MoveIt 2 config: `config/arm_sim.srdf` (planning groups, group states, virtual joint, disabled collision pairs), `kinematics.yaml`, `joint_limits.yaml`, `ompl_planning.yaml`, `moveit_controllers.yaml`, and two launch files: `move_group.launch.py` (used with Gazebo) and `demo.launch.py` (Gazebo-free, mock hardware). |
| `arm_sim_gazebo` | ament_cmake | `worlds/pick_place.world` (ground, pick object, drop-zone pad, static obstacle), `config/objects.yaml` (single source of truth for those poses/sizes), and the launch files that spawn the robot, start controllers, and bring the whole sim up: `pick_place_sim.launch.py`. |
| `arm_sim_pick_place` | ament_python | Bonus automation: `pick_place_node.py` (moveit_py) drives the pre-grasp -> grasp -> place sequence, attaches/detaches the object, and adds a static obstacle mid-sequence to demonstrate collision-aware re-planning. |

## Building

```bash
docker compose build
```

or natively (ROS 2 Jazzy + Gazebo Harmonic already installed):

```bash
cd 3task_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

## Launching

### Docker (recommended - matches the grading environment)

```bash
docker compose up --build
```

Open **http://localhost:6080/vnc.html** in a browser. Gazebo starts
with the arm, the pick object (red cube), the drop zone (green pad),
and physics running; RViz opens a few seconds later with the
MotionPlanning panel already pointed at the `arm` group.

To run the bonus Python pick-and-place sequence once the sim is up:

```bash
docker exec -it arm_sim_task3 bash -lc \
  "source /opt/ros/jazzy/setup.bash && source install/setup.bash && \
   ros2 run arm_sim_pick_place pick_place_node"
```

(Watch the `move_group` log in the container for `You can start
planning now!` before running it — that confirms the planning scene
and controllers are actually ready.)

### Native, full sim

```bash
ros2 launch arm_sim_gazebo pick_place_sim.launch.py
# in a second terminal:
ros2 run arm_sim_pick_place pick_place_node
```

### Native, Gazebo-free planning demo (RViz + mock hardware)

Useful for quickly checking planning groups / IK without paying the
Gazebo startup cost:

```bash
ros2 launch arm_sim_moveit_config demo.launch.py
```

### Native, URDF-only sanity check (no MoveIt, no Gazebo)

```bash
ros2 launch arm_sim display.launch.py
```

## Manual pick-and-place from RViz (non-bonus path)

With either `pick_place_sim.launch.py` or `demo.launch.py` running,
use RViz's **MotionPlanning** panel: select the `arm` planning group,
drag the interactive marker to a pre-grasp pose above the red cube,
**Plan & Execute**; switch to the `gripper` group and pick the
`closed` goal state to close the gripper; drag the `arm` group to the
green drop-zone pad, plan/execute, then set `gripper` to `open`. This
exercises the exact same planning groups/pipeline as the bonus script,
just driven by hand instead of `moveit_py`.

## Implementation notes

* **Why "6-DOF" but 5 revolute joints in the SRDF `arm` group.** The
  vendor CAD export (`urdf/arm_sim.csv`) labels its axes `Axis1..Axis6`,
  where `Axis6` is the gripper open/close joint - i.e. the assembly is
  nominally "6-axis" counting the gripper actuator. The arm's actual
  reach chain (`base_joint -> shoulder_joint -> elbow_joint ->
  wrist_joint -> roller_joint`) has 5 revolute DOF; the gripper's two
  prismatic joints share one DOF via a `<mimic>` constraint. This is
  reflected as-is rather than fabricating an extra joint that isn't in
  the source URDF.
* **`tcp_link`.** Added as a fixed child of `link6`, offset toward the
  finger tips (`xyz="0 -0.02 0.15"`), used as the MoveIt IK tip / EEF
  link and the attach point for the picked object. The offset is an
  approximation from the finger mesh dimensions in the CAD export, not
  a measured value - see "Debug cases" below.
* **Mimic joint & Gazebo.** `gripper_joint2` keeps its native URDF
  `<mimic>` tag and is *not* listed in the `<ros2_control>` block.
  Gazebo Harmonic's DART physics enforces the mimic constraint
  directly from that tag, so only `gripper_joint1` needs a
  command/state interface and a controller
  (`position_controllers/GripperActionController`).
* **One controller config, two hardware backends.** `arm_sim/config/ros2_controllers.yaml`
  is loaded both by the `gz_ros2_control` plugin (real Gazebo physics)
  and by a plain `ros2_control_node` with `mock_components/GenericSystem`
  in `demo.launch.py`. MoveIt's `moveit_controllers.yaml` talks to the
  same `arm_controller` / `gripper_controller` action names either way,
  so the planning + execution pipeline is identical in both modes.
* **Single source of truth for scene geometry.** `arm_sim_gazebo/config/objects.yaml`
  defines the pick object, drop zone, and obstacle poses/sizes. The
  Gazebo world (`worlds/pick_place.world`) and the MoveIt planning
  scene (`arm_sim_pick_place/scene_setup.py`) are both built from
  those same numbers so what you see in Gazebo matches what MoveIt
  reasons about.
* **Obstacle-aware planning (Bonus 3).** The static `obstacle` box is
  intentionally *not* added to the planning scene until after the
  grasp+retreat stage, so the transit-to-drop-zone plan is the one
  that has to route around it - the log clearly separates "planning
  without obstacle" from "planning with obstacle" for the report/video.

## Debug cases (see also `docs/TECHNICAL_REPORT.md`)

This workspace was authored and reviewed without a live ROS 2 /
Gazebo / MoveIt runtime available in the authoring environment, so
treat the pose numbers as a documented starting point, not
pre-verified values. Expect to iterate on:

1. **`tcp_link` offset / grasp orientation.** The `0 -0.02 0.15`
   offset and the identity-orientation pose targets in
   `pick_place_node.py` are estimates. Once running, echo
   `tf2_echo world tcp_link` at a few joint configurations and adjust
   the offset / target orientation to get a genuine top-down grasp.
2. **Reachability of `config/objects.yaml` poses.** `pick_object`,
   `drop_zone`, and `obstacle` poses are chosen to be "plausibly in
   front of the arm", not solved via inverse kinematics ahead of time.
   If `arm.plan()` fails in `pick_place_node.py`, pull the poses in
   closer to the base first.
3. **Gripper open/closed values.** `gripper_joint1` limits are `[0,
   0.05]`; `open`/`closed` group states use the two extremes. If the
   4 cm pick cube doesn't actually get gripped between the finger
   meshes at `closed`, narrow the gap by editing the `closed`
   `group_state` in `config/arm_sim.srdf` rather than the joint limit.
4. **Controller spawn timing under Gazebo.** `controllers.launch.py`
   uses fixed `TimerAction` delays (4-6.5 s) to wait for
   `gz_ros2_control`'s controller_manager to exist before spawning
   controllers. On a slower machine, increase those delays rather than
   assuming a spawner failure means something else is wrong.
5. **`moveit_py` attach/detach API drift.** `pick_place_node.py`'s
   `attach_object`/`detach_object` helpers try the method names
   documented for recent MoveIt 2 releases and log a warning (without
   crashing) if a given `moveit_py` build exposes a different name -
   check that warning first if the object doesn't visually "stick" to
   the gripper.

## Submission checklist (outside the scope of this zip)

This zip contains the ROS 2 packages, Dockerization, README, and
`docs/TECHNICAL_REPORT.md`. It does **not** contain a GitHub repo push
or a recorded demonstration video - both are required separately per
the assignment's submission guidelines and need to be produced by
actually running the sim (screen-recording the noVNC tab is the
simplest route, given the Docker GUI setup above).
