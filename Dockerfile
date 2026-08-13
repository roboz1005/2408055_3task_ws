# Task 3: 6-DOF Robotic Arm Manipulation (MoveIt 2)
# ROS 2 Jazzy + Gazebo Harmonic (via ros-jazzy-ros-gz) + MoveIt 2
#
# GUI strategy: identical approach to Task 1's Dockerfile. Rather than
# relying on host X11 forwarding (which behaves differently - or not
# at all - across native Linux, Docker Desktop on Windows/WSL2, and
# Docker Desktop on macOS), this image runs its own virtual display
# (Xvfb) plus a VNC server exposed to the browser via noVNC. That makes
# "docker compose up" show Gazebo + RViz identically on any host OS:
# just open http://localhost:6080/vnc.html.
FROM osrf/ros:jazzy-desktop

ENV DEBIAN_FRONTEND=noninteractive
ENV ROS_DISTRO=jazzy
# No real GPU is available inside the virtual display, so force Mesa's
# software (llvmpipe) renderer. Slower than hardware acceleration, but
# always works, regardless of host GPU/driver/passthrough support.
ENV LIBGL_ALWAYS_SOFTWARE=1

RUN apt-get update && apt-get install -y --no-install-recommends \
    # Gazebo Harmonic + ROS 2 <-> Gazebo bridge
    ros-${ROS_DISTRO}-ros-gz \
    ros-${ROS_DISTRO}-ros-gz-sim \
    ros-${ROS_DISTRO}-ros-gz-bridge \
    ros-${ROS_DISTRO}-ros-gz-interfaces \
    ros-${ROS_DISTRO}-gz-ros2-control \
    # ros2_control stack
    ros-${ROS_DISTRO}-ros2-control \
    ros-${ROS_DISTRO}-ros2-controllers \
    ros-${ROS_DISTRO}-controller-manager \
    ros-${ROS_DISTRO}-joint-state-broadcaster \
    ros-${ROS_DISTRO}-joint-trajectory-controller \
    ros-${ROS_DISTRO}-position-controllers \
    # MoveIt 2 + Python bindings (moveit_py) for the bonus automation
    ros-${ROS_DISTRO}-moveit \
    ros-${ROS_DISTRO}-moveit-py \
    ros-${ROS_DISTRO}-moveit-configs-utils \
    ros-${ROS_DISTRO}-moveit-planners-ompl \
    ros-${ROS_DISTRO}-moveit-kinematics \
    ros-${ROS_DISTRO}-moveit-ros-visualization \
    # Description / display tooling used by both packages
    ros-${ROS_DISTRO}-robot-state-publisher \
    ros-${ROS_DISTRO}-joint-state-publisher \
    ros-${ROS_DISTRO}-joint-state-publisher-gui \
    ros-${ROS_DISTRO}-xacro \
    ros-${ROS_DISTRO}-tf2-ros \
    ros-${ROS_DISTRO}-tf2-tools \
    ros-${ROS_DISTRO}-rviz2 \
    python3-pip \
    python3-yaml \
    # Software GL stack for Gazebo's ogre2 renderer
    libgl1-mesa-dri \
    libglx-mesa0 \
    mesa-utils \
    # Qt6 xcb platform-plugin dependencies (fixes: "xcb-cursor0 or
    # libxcb-cursor0 is needed to load the Qt xcb platform plugin")
    libxcb-cursor0 \
    libxcb-icccm4 \
    libxcb-image0 \
    libxcb-keysyms1 \
    libxcb-randr0 \
    libxcb-render-util0 \
    libxcb-shape0 \
    libxcb-xinerama0 \
    libxcb-xkb1 \
    libxkbcommon-x11-0 \
    # Virtual display + VNC/noVNC stack
    xvfb \
    x11vnc \
    novnc \
    websockify \
    fluxbox \
    x11-utils \
    && rm -rf /var/lib/apt/lists/*

# ---------------------------------------------------------------------------
# Workspace
# ---------------------------------------------------------------------------
ENV WS=/root/ros2_ws
WORKDIR ${WS}
COPY src ${WS}/src

RUN /bin/bash -c "source /opt/ros/${ROS_DISTRO}/setup.bash && \
    rosdep update --rosdistro=${ROS_DISTRO} || true && \
    rosdep install --from-paths src --ignore-src -r -y --rosdistro=${ROS_DISTRO} || true && \
    colcon build --symlink-install"

# ---------------------------------------------------------------------------
# Entrypoint: start Xvfb + a window manager + VNC + noVNC, then the workspace
# ---------------------------------------------------------------------------
COPY docker-entrypoint.sh /docker-entrypoint.sh
RUN chmod +x /docker-entrypoint.sh

EXPOSE 6080
ENTRYPOINT ["/docker-entrypoint.sh"]
CMD ["ros2", "launch", "arm_sim_gazebo", "pick_place_sim.launch.py"]
