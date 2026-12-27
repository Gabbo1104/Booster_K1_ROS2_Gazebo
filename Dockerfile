FROM ubuntu:26.04

ENV DEBIAN_FRONTEND=noninteractive \
    TZ=Etc/UTC \
    LANG=C.UTF-8 \
    LC_ALL=C.UTF-8

# 1. Base utilities + official ROS 2 Lyrical & OSRF Gazebo (resolute) repositories
RUN apt-get update && apt-get install -y --no-install-recommends \
        ca-certificates \
        curl \
        gnupg2 \
        lsb-release \
        sudo \
        git \
        bash-completion \
        procps \
        psmisc \
    && ARCH="$(dpkg --print-architecture)" \
    && curl -fsSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
        | gpg --dearmor -o /usr/share/keyrings/ros-archive-keyring.gpg \
    && echo "deb [arch=${ARCH} signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu resolute main" \
        > /etc/apt/sources.list.d/ros2.list \
    && curl -fsSL https://packages.osrfoundation.org/gazebo.gpg \
        -o /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg \
    && echo "deb [arch=${ARCH} signed-by=/usr/share/keyrings/pkgs-osrf-archive-keyring.gpg] https://packages.osrfoundation.org/gazebo/ubuntu-stable resolute main" \
        > /etc/apt/sources.list.d/gazebo-stable.list \
    && apt-get update && apt-get install -y --no-install-recommends \
        python3.14 \
        python3.14-venv \
        python3.14-dev \
        ros-dev-tools \
        ros-lyrical-desktop \
        ros-lyrical-ros-gz \
        ros-lyrical-gz-ros2-control \
        ros-lyrical-ros2-control \
        ros-lyrical-ros2-controllers \
        ros-lyrical-robot-state-publisher \
        ros-lyrical-xacro \
        gz-jetty \
        mesa-utils \
        libgl1 \
        libgl1-mesa-dri \
        libegl1 \
        libvulkan1 \
        mesa-vulkan-drivers \
        x11-xserver-utils \
    && rm -rf /var/lib/apt/lists/*

# 2. Install uv package manager
COPY --from=ghcr.io/astral-sh/uv:latest /uv /uvx /usr/local/bin/

# 3. Create layer-cached Python 3.14 virtualenv outside /workspace
COPY requirements.txt /tmp/requirements.txt
RUN uv venv --python /usr/bin/python3.14 --system-site-packages /opt/booster_venv \
    && uv pip install --python /opt/booster_venv/bin/python -r /tmp/requirements.txt \
    && rm /tmp/requirements.txt \
    && bash -c "source /opt/ros/lyrical/setup.bash && /opt/booster_venv/bin/python -c 'import rclpy, cv2, cv_bridge, pinocchio, onnxruntime, numba, py_trees, fastapi'"

# 4. Pre-build ROS 2 workspace in /opt/booster_ws for instant 1-command demo
COPY src /opt/booster_ws/src
RUN bash -c "source /opt/ros/lyrical/setup.bash && source /opt/booster_venv/bin/activate && cd /opt/booster_ws && colcon build"

# 5. Configure non-root user 'ubuntu' (UID 1000) safely for Ubuntu 26.04
RUN id -u ubuntu >/dev/null 2>&1 || useradd -m -s /bin/bash -u 1000 ubuntu \
    && groupadd -f render \
    && groupadd -f video \
    && usermod -aG sudo,video,render ubuntu \
    && echo "ubuntu ALL=(ALL) NOPASSWD:ALL" > /etc/sudoers.d/ubuntu \
    && chmod 0440 /etc/sudoers.d/ubuntu \
    && mkdir -p /workspace/build /workspace/install /workspace/log /home/ubuntu/.cache/numba \
    && chown -R ubuntu:ubuntu /workspace /home/ubuntu/.cache

# 6. Runtime environment defaults
ENV VIRTUAL_ENV=/opt/booster_venv \
    PATH="/opt/booster_venv/bin:${PATH}" \
    NUMBA_CACHE_DIR=/home/ubuntu/.cache/numba \
    ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
    QT_X11_NO_MITSHM=1

# 7. Install container helper scripts
COPY docker/entrypoint.sh /usr/local/bin/booster-entrypoint.sh
COPY docker/demo_launch.sh /usr/local/bin/booster-demo.sh
RUN chmod +x /usr/local/bin/booster-entrypoint.sh /usr/local/bin/booster-demo.sh

# 8. Auto-source ROS 2 + venv + workspaces in login and interactive bash shells
RUN cat <<'EOF' > /etc/profile.d/booster_k1.sh
# >>> Booster K1 ROS 2 environment >>>
if [ -z "${BOOSTER_K1_ENV_LOADED:-}" ]; then
    export BOOSTER_K1_ENV_LOADED=1
    if [ -f /opt/ros/lyrical/setup.bash ]; then
        source /opt/ros/lyrical/setup.bash
    fi
    if [ -f /opt/booster_venv/bin/activate ]; then
        source /opt/booster_venv/bin/activate
    fi
    if [ -f /opt/booster_ws/install/setup.bash ]; then
        source /opt/booster_ws/install/setup.bash
    fi
    if [ -f /workspace/install/setup.bash ]; then
        source /workspace/install/setup.bash
    fi
    export ROS_AUTOMATIC_DISCOVERY_RANGE="${ROS_AUTOMATIC_DISCOVERY_RANGE:-LOCALHOST}"
fi
# <<< Booster K1 ROS 2 environment <<<
EOF
RUN chmod 0644 /etc/profile.d/booster_k1.sh \
    && printf '\nif [ -f /etc/profile.d/booster_k1.sh ]; then\n    . /etc/profile.d/booster_k1.sh\nfi\n' >> /etc/bash.bashrc

WORKDIR /workspace
USER ubuntu

ENTRYPOINT ["/usr/local/bin/booster-entrypoint.sh"]
CMD ["bash"]
