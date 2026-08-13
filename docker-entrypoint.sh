#!/bin/bash
set -e

# ---------------------------------------------------------------------------
# Virtual display + VNC/noVNC stack. This is what lets the Gazebo and RViz
# GUIs appear in a browser tab regardless of host OS (no host X server,
# xhost, or GPU device passthrough required).
# ---------------------------------------------------------------------------
export DISPLAY=:99

Xvfb ${DISPLAY} -screen 0 1600x900x24 >/tmp/xvfb.log 2>&1 &
# Give Xvfb a moment to create the display before anything tries to use it.
for _ in $(seq 1 20); do
    xdpyinfo -display ${DISPLAY} >/dev/null 2>&1 && break
    sleep 0.5
done

fluxbox >/tmp/fluxbox.log 2>&1 &

x11vnc -display ${DISPLAY} -forever -shared -nopw -rfbport 5900 -quiet \
    >/tmp/x11vnc.log 2>&1 &

websockify --web=/usr/share/novnc 6080 localhost:5900 >/tmp/websockify.log 2>&1 &

echo "=============================================================="
echo " GUI (Gazebo + RViz) is available in your browser at:"
echo "   http://localhost:6080/vnc.html"
echo "=============================================================="

# ---------------------------------------------------------------------------
# ROS 2 workspace
# ---------------------------------------------------------------------------
source /opt/ros/${ROS_DISTRO}/setup.bash
source /root/ros2_ws/install/setup.bash

exec "$@"
