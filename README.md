# Task 3 - 6-DOF Robotic Arm Manipulation (MoveIt 2)

ROS 2 **Jazzy** + Gazebo **Harmonic** + **MoveIt 2**, built around the
`arm_sim` URDF from `WakifRajin/urdf-library` (`arm_sim` folder). The
GUI (Gazebo + RViz) is hosted the same way as Task 1: a virtual
display + noVNC stack inside the container, browsable at
**http://localhost:6080/vnc.html** with no host X server, `xhost`, or
GPU passthrough required.

> **Status note:** the bonus `pick_place_node` (`moveit_py`
> automation) currently fails at startup with `RuntimeError: Failed
> to load planning pipelines from parameter server` — see "Known
> issue: bonus automation node" below. The core task (collision
> objects + 3-stage pick-and-place motion) does **not** depend on it
> and is fully covered by the manual RViz path documented below,
> which is now the primary supported way to run this task.

** Click below for the video ** 
[![2408055_3task_ws](https://img.youtube.com/vi/wOW9UZKeNo8/maxresdefault.jpg)](https://www.youtube.com/watch?v=wOW9UZKeNo8)
## Packages in this workspace

| Package | Type | What it does |
|---|---|---|
| `arm_sim` | ament_cmake | Robot description: meshes, `urdf/arm_sim.urdf.xacro` (geometry + `tcp_link` + `ros2_control` + `gz_ros2_control` gazebo plugin), the shared `config/ros2_controllers.yaml`, and a standalone `display.launch.py` for a quick RViz-only sanity check. |
| `arm_sim_moveit_config` | ament_cmake | Hand-written MoveIt 2 config: `config/arm_sim.srdf` (planning groups, group states, virtual joint, disabled collision pairs), `kinematics.yaml`, `joint_limits.yaml`, `ompl_planning.yaml`, `moveit_controllers.yaml`, `moveit_cpp.yaml` (separate pipeline config required by `moveit_py`/`MoveItPy`, distinct from what `move_group` reads out of `ompl_planning.yaml`), and two launch files: `move_group.launch.py` (used with Gazebo) and `demo.launch.py` (Gazebo-free, mock hardware). |
| `arm_sim_gazebo` | ament_cmake | `worlds/pick_place.world` (ground, pick object, drop-zone pad, static obstacle), `config/objects.yaml` (single source of truth for those poses/sizes), and the launch files that spawn the robot, start controllers, and bring the whole sim up: `pick_place_sim.launch.py`. |
| `arm_sim_pick_place` | ament_python | `scene_setup.py` (shared collision-object builder, reads `objects.yaml`), `publish_scene_objects.py` (**recommended path** — plain topic publisher that pushes `pick_object`/`drop_zone` into the planning scene with no `moveit_py` dependency, for the manual RViz workflow), and the bonus automation `pick_place_node.py` (`moveit_py`) which is meant to drive the full pre-grasp -> grasp -> place sequence, attach/detach the object, and add a static obstacle mid-sequence — currently broken, see below. |

## Building

### Docker

```bash
docker compose build
```


## Docker (recommended - matches the grading environment)

### Launch

```bash
docker compose up --build
```

Open **http://localhost:6080/vnc.html** in a browser. Gazebo starts
with the arm, the pick object (red cube), the drop zone (green pad),
and physics running; RViz opens a few seconds later with the
MotionPlanning panel already pointed at the `arm` group.

Watch the `move_group` log in the container for `You can start
planning now!` before continuing — that confirms the planning scene
and controllers are actually ready.

### Load the pick object and drop zone into the planning scene

```bash
docker exec -it arm_sim_task3 bash -lc \
  "source /opt/ros/jazzy/setup.bash && source install/setup.bash && \
   ros2 run arm_sim_pick_place publish_scene_objects"
```

### Manual pick-and-place from RViz

In RViz's **MotionPlanning** panel, select the top-toolbar
**Interact** tool (not "Move Camera"), then for each stage below,
drag the interactive marker and click **Plan & Execute**:

| Stage | Planning Group | Target |
|---|---|---|
| Pre-grasp | `arm` | above the pick cube, `x=0.35, y=0.20, z≈0.17` |
| Grasp (descend) | `arm` | `x=0.35, y=0.20, z≈0.045` |
| Grasp (close) | `gripper` | goal state `closed` |
| Place (approach) | `arm` | above the drop pad, `x=0.30, y=-0.25, z≈0.15` |
| Place (release) | `gripper` | goal state `open` |

(Coordinates are derived from `arm_sim_gazebo/config/objects.yaml`:
`pick_object` top at `(0.35, 0.20, 0.02)` + `pregrasp_offset_z 0.15`
/ `grasp_offset_z 0.025`; `drop_zone` at `(0.30, -0.25, 0.0025)` +
`place_offset_z 0.15`.)

---
### Native

(ROS 2 Jazzy + Gazebo Harmonic already installed)

```bash
cd 3task_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```
### Launch — full sim (Gazebo + RViz)

```bash
ros2 launch arm_sim_gazebo pick_place_sim.launch.py
```

Wait for `You can start planning now!` in this terminal.

### Launch — Gazebo-free planning demo (RViz + mock hardware)

Useful for quickly checking planning groups / IK without paying the
Gazebo startup cost:

```bash
ros2 launch arm_sim_moveit_config demo.launch.py
```

Wait for `You can start planning now!` in this terminal.

### Launch — URDF-only sanity check (no MoveIt, no Gazebo)

```bash
ros2 launch arm_sim display.launch.py
```

### Load the pick object and drop zone into the planning scene

In a second terminal, once whichever launch above has printed
`You can start planning now!`:

```bash
ros2 run arm_sim_pick_place publish_scene_objects
```

### Manual pick-and-place from RViz

In RViz's **MotionPlanning** panel, select the top-toolbar
**Interact** tool (not "Move Camera"), then for each stage below,
drag the interactive marker and click **Plan & Execute**:

| Stage | Planning Group | Target |
|---|---|---|
| Pre-grasp | `arm` | above the pick cube, `x=0.35, y=0.20, z≈0.17` |
| Grasp (descend) | `arm` | `x=0.35, y=0.20, z≈0.045` |
| Grasp (close) | `gripper` | goal state `closed` |
| Place (approach) | `arm` | above the drop pad, `x=0.30, y=-0.25, z≈0.15` |
| Place (release) | `gripper` | goal state `open` |

(Coordinates are derived from `arm_sim_gazebo/config/objects.yaml`:
`pick_object` top at `(0.35, 0.20, 0.02)` + `pregrasp_offset_z 0.15`
/ `grasp_offset_z 0.025`; `drop_zone` at `(0.30, -0.25, 0.0025)` +
`place_offset_z 0.15`.)

---

Both paths exercise the exact same planning groups/collision
geometry the bonus script targets, just driven by hand instead of
`moveit_py` — and both work whether or not the bonus node (below) is
fixed.

## Known issue: bonus automation node

`ros2 run arm_sim_pick_place pick_place_node` (and
`ros2 launch arm_sim_pick_place pick_place.launch.py`) currently
crashes on startup:

```
RuntimeError: Failed to load planning pipelines from parameter server
```

Root cause: `move_group` and `moveit_py`'s `MoveItPy` read pipeline
config from **different parameter shapes**. `move_group` reads the
flat `planning_pipelines: [...]` / `ompl.*` keys that
`MoveItConfigsBuilder.planning_pipelines()` produces from
`ompl_planning.yaml`. `MoveItPy`'s underlying `moveit_cpp` additionally
requires a nested `planning_pipelines.pipeline_names: [...]` key, which
only comes from a **separate** `moveit_cpp.yaml` loaded via
`.moveit_cpp(file_path=...)` in the builder chain. That file
(`arm_sim_moveit_config/config/moveit_cpp.yaml`) has been added, and
`pick_place.launch.py` calls `.moveit_cpp(...)` with it — but as of
this writing the resulting parameter set still doesn't reach
`MoveItPy` correctly (confirmed via a temporary parameter dump:
`planning_pipelines.pipeline_names` is still absent from what the
node actually receives, even though the same values are present
under the flat keys `move_group` uses). Not yet resolved; worth
checking for a `moveit_py`/`moveit_configs_utils` version mismatch
next. **Does not block the core task** — use the manual RViz path
above.
