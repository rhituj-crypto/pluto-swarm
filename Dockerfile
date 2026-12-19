# syntax=docker/dockerfile:1.6
#
# Pluto swarm (swarm_v4): ROS 2 Jazzy simulation + real-drone bridge.
#
# Why these choices (all taken from the repo, not guessed):
#   * ROS 2 Jazzy on Ubuntu 24.04 is the only supported target (README "Prerequisites").
#   * OpenCV comes from apt (python3-opencv 4.6). The code ships its own ArUco shim
#     (state_layer/cv_aruco_compat.py) and says NOT to pip-install a second OpenCV, because that would
#     shadow the cv2 used by cv_bridge. So this image never pip-installs opencv.
#   * numpy / scipy / pyyaml also come from apt, so everything shares one numpy.
#   * pybullet has no Linux wheels, so it is compiled in a throw-away builder stage and only the wheel is
#     copied into the final image (no compilers in the final image).
#   * The launch scripts run `colcon build --symlink-install` themselves; we also build once at image build
#     time so a plain `docker run` works immediately and the build is cached.
#
# Build args (all optional):
#   WITH_PYBULLET=1     compile + install pybullet (fallback viewer, used by --pybullet). Set 0 to skip the long compile.
#   WITH_GUI_TOOLS=1    install rviz2 + rqt_image_view (--rviz / --image-view).
#   WITH_WEB_DESKTOP=1  install the browser-viewable virtual desktop (port 6080).
#   WITH_GAZEBO=1       install Gazebo Harmonic (the default viewer). Set 0 to fall back to PyBullet only.
#   USER_UID / USER_GID uid/gid of the in-container user (match your host user so bind-mounted files stay yours).

ARG ROS_DISTRO=jazzy

# ----------------------------------------------------------------------------------------------------------------
# Stage 1: build the pybullet wheel (needs a compiler; the final image does not)
# ----------------------------------------------------------------------------------------------------------------
FROM ros:${ROS_DISTRO}-ros-base AS pybullet-builder
ARG WITH_PYBULLET=1
ENV DEBIAN_FRONTEND=noninteractive \
    PIP_BREAK_SYSTEM_PACKAGES=1 \
    PIP_DISABLE_PIP_VERSION_CHECK=1
RUN mkdir -p /wheels
RUN if [ "${WITH_PYBULLET}" = "1" ]; then \
      apt-get update && apt-get install -y --no-install-recommends \
        build-essential python3-dev python3-pip python3-setuptools python3-wheel \
        libx11-dev libgl1-mesa-dev \
      && rm -rf /var/lib/apt/lists/* \
      && pip wheel --no-deps --wheel-dir /wheels pybullet; \
    fi

# ----------------------------------------------------------------------------------------------------------------
# Stage 2: runtime image
# ----------------------------------------------------------------------------------------------------------------
FROM ros:${ROS_DISTRO}-ros-base AS runtime
ARG ROS_DISTRO
ARG WITH_PYBULLET=1
ARG WITH_GUI_TOOLS=1
ARG WITH_GAZEBO=1
ARG WITH_WEB_DESKTOP=1
ARG USER_UID=1000
ARG USER_GID=1000

ENV DEBIAN_FRONTEND=noninteractive \
    ROS_DISTRO=${ROS_DISTRO} \
    PIP_BREAK_SYSTEM_PACKAGES=1 \
    PIP_DISABLE_PIP_VERSION_CHECK=1 \
    PYTHONUNBUFFERED=1 \
    WS=/ws

# Core runtime + test dependencies (apt only, see header).
# python3-pytest / python3-matplotlib: README "Running Tests" and tools/planner_benchmark.py.
# The GL / X11 libs let the PyBullet window open when DISPLAY is forwarded.
RUN apt-get update && apt-get install -y --no-install-recommends \
      python3-pip \
      python3-numpy python3-scipy python3-opencv python3-yaml \
      python3-pytest python3-matplotlib \
      python3-colcon-common-extensions \
      ros-${ROS_DISTRO}-rclpy \
      ros-${ROS_DISTRO}-std-msgs ros-${ROS_DISTRO}-builtin-interfaces ros-${ROS_DISTRO}-geometry-msgs \
      ros-${ROS_DISTRO}-nav-msgs ros-${ROS_DISTRO}-sensor-msgs ros-${ROS_DISTRO}-trajectory-msgs \
      ros-${ROS_DISTRO}-visualization-msgs ros-${ROS_DISTRO}-rosgraph-msgs \
      libgl1 libglx-mesa0 libgl1-mesa-dri libegl1 libglu1-mesa \
      libx11-6 libxext6 libxrandr2 libxi6 libxcursor1 libxinerama1 libxkbcommon-x11-0 \
      procps iputils-ping net-tools curl ca-certificates \
    && rm -rf /var/lib/apt/lists/*

# Optional: RViz2 + rqt_image_view
RUN if [ "${WITH_GUI_TOOLS}" = "1" ]; then \
      apt-get update && apt-get install -y --no-install-recommends \
        ros-${ROS_DISTRO}-rviz2 ros-${ROS_DISTRO}-rqt-image-view \
      && rm -rf /var/lib/apt/lists/*; \
    fi

# Optional: Gazebo Harmonic (from the OSRF apt repo) for --gazebo / --viewer gazebo
RUN if [ "${WITH_GAZEBO}" = "1" ]; then \
      curl -fsSL https://packages.osrfoundation.org/gazebo.gpg -o /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg \
      && echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/pkgs-osrf-archive-keyring.gpg] http://packages.osrfoundation.org/gazebo/ubuntu-stable $(. /etc/os-release && echo $VERSION_CODENAME) main" \
         > /etc/apt/sources.list.d/gazebo-stable.list \
      && apt-get update && apt-get install -y --no-install-recommends \
         gz-harmonic python3-gz-transport13 python3-gz-msgs10 \
      && rm -rf /var/lib/apt/lists/*; \
    fi

# Optional: browser-viewable virtual desktop (Xvfb + openbox + x11vnc + noVNC) so the 3-D window works on Docker Desktop
# and on machines without X11 forwarding. See docker/web-desktop.sh.
RUN if [ "${WITH_WEB_DESKTOP}" = "1" ]; then \
      apt-get update && apt-get install -y --no-install-recommends \
        xvfb x11vnc novnc websockify openbox x11-utils \
      && rm -rf /var/lib/apt/lists/* \
      && mkdir -p /tmp/.X11-unix && chmod 1777 /tmp/.X11-unix; \
    fi

# pybullet wheel from stage 1 (empty directory when WITH_PYBULLET=0)
COPY --from=pybullet-builder /wheels /tmp/wheels
RUN if ls /tmp/wheels/*.whl >/dev/null 2>&1; then pip install --no-deps /tmp/wheels/*.whl; fi \
    && rm -rf /tmp/wheels

# Non-root user (ubuntu:24.04 images ship a default 'ubuntu' user with uid 1000: free that id first).
RUN (getent passwd ${USER_UID} | cut -d: -f1 | xargs -r userdel -r 2>/dev/null || true) \
    && (getent group ${USER_GID} | cut -d: -f1 | xargs -r groupdel 2>/dev/null || true) \
    && groupadd --gid ${USER_GID} swarm \
    && useradd --uid ${USER_UID} --gid ${USER_GID} --create-home --shell /bin/bash swarm \
    && mkdir -p /home/swarm/.ros/swarm_v4 /home/swarm/swarm_sim_logs /home/swarm/swarm_hw_logs ${WS} \
    && chown -R swarm:swarm /home/swarm ${WS}

# Source, then build the ROS workspace once (symlink-install, exactly what run_v4_mission.sh does).
WORKDIR ${WS}
COPY --chown=swarm:swarm . ${WS}

# Windows checkouts turn every file into CRLF, which breaks bash scripts (docs/FAILSAFE_SUPERVISOR.md, section 8).
# Normalise shell scripts and make them executable, whatever the build context looked like.
RUN find ${WS} -maxdepth 2 -type f -name '*.sh' -exec sed -i 's/\r$//' {} + \
    && find ${WS} -maxdepth 2 -type f -name '*.sh' -exec chmod +x {} + \
    && sed -i 's/\r$//' ${WS}/docker/entrypoint.sh && chmod +x ${WS}/docker/entrypoint.sh \
    && sed -i 's/\r$//' ${WS}/docker/web-desktop.sh && chmod +x ${WS}/docker/web-desktop.sh \
    && install -m 0755 ${WS}/docker/entrypoint.sh /usr/local/bin/swarm-entrypoint \
    && install -m 0755 ${WS}/docker/web-desktop.sh /usr/local/bin/swarm-web-desktop \
    && install -m 0755 ${WS}/docker/netcam_tracker.sh /usr/local/bin/swarm-netcam-tracker \
    && install -m 0755 ${WS}/docker/fly.sh /usr/local/bin/swarm-fly

# Network camera pipeline (tag netcam, 2026-12-05): the D455 tracker runs INSIDE the container and gets its frames from
# tools/d455_stream_server.py on the host (Windows / Ubuntu, camera on USB). Own venv (opencv-contrib + pyrealsense2, like
# the host tracker's .venv_jazzy), source copied to /opt/d455_tracker so the bind mount of the repo cannot hide it.
# WITH_TRACKER=0 or no tracker in the build context: skipped (the netcam service then says so).
ARG WITH_TRACKER=1
RUN TRK=${WS}/d455f_aruco/d455f_aruco_ros2; \
    if [ "${WITH_TRACKER}" = "1" ] && [ -f "$TRK/requirements.txt" ] && [ -f "$TRK/network_source.py" ]; then \
      apt-get update && apt-get install -y --no-install-recommends python3-venv && rm -rf /var/lib/apt/lists/* \
      && python3 -m venv --system-site-packages /opt/tracker-venv \
      && /opt/tracker-venv/bin/pip install --no-cache-dir -r "$TRK/requirements.txt" "scipy>=1.13" \
      && mkdir -p /opt/d455_tracker && cp "$TRK"/*.py "$TRK/requirements.txt" /opt/d455_tracker/ \
      && cd /opt/d455_tracker && /opt/tracker-venv/bin/python -c "import cv2, numpy, pyrealsense2, network_source, \
d455f_aruco_localization; cv2.aruco; print('netcam tracker OK  opencv', cv2.__version__, 'numpy', numpy.__version__)"; \
    else echo "NOTE: camera tracker source not in the build context: netcam service unavailable"; fi

USER swarm
RUN . /opt/ros/${ROS_DISTRO}/setup.sh \
    && colcon build --symlink-install \
    && test -f ${WS}/install/setup.bash

# Fail the image build now (not at 2 a.m. in the lab) if the Python stack is wrong.
RUN . /opt/ros/${ROS_DISTRO}/setup.sh && . ${WS}/install/setup.sh \
    && python3 -c "import numpy, scipy, yaml, cv2, rclpy; \
cv2.aruco; \
from swarm_v4.state_layer import cv_aruco_compat; \
from swarm_v4.rgb import estimator, perception; \
print('python deps OK  numpy', numpy.__version__, 'scipy', scipy.__version__, 'opencv', cv2.__version__)" \
    && ros2 pkg executables swarm_v4 | grep -q pluto_bridge_node \
    && ros2 pkg executables swarm_v4 | grep -q rgb_estimator_node \
    && ros2 pkg executables swarm_v4 | grep -q v4_rgb_perception_node

# 8080 = browser-fed webcam page of the hardware mission (docs/HARDWARE_INTERFACE.md)
# 6080 = noVNC web desktop (swarm-web-desktop)
EXPOSE 8080 6080

ENTRYPOINT ["/usr/local/bin/swarm-entrypoint"]
CMD ["bash"]
