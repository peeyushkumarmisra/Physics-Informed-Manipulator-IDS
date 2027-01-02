# ids.Dockerfile: image for the intrusion detection system and the keystore tool; no Gazebo, so the IDS never depends on the simulator it watches.
# --- Baseline ---
# :ST: ROS 2 Jazzy (ros-base) on Ubuntu 24.04, without desktop tools
FROM ros:jazzy-ros-base

# :ST: a non-root user whose IDs match a typical host user, so mounted files keep sane owners
ARG USERNAME=dev
ARG USER_UID=1000
ARG USER_GID=1000
ENV DEBIAN_FRONTEND=noninteractive

# --- Project additions ---
# :SP: toolchain and the libraries the IDS links against: Pinocchio, yaml-cpp, gtest, Cyclone DDS and MCAP
RUN apt-get update && apt-get install -y --no-install-recommends \
      sudo build-essential cmake git \
      python3-pip python3-colcon-common-extensions python3-rosdep \
      libyaml-cpp-dev libgtest-dev libeigen3-dev \
      ros-jazzy-rmw-cyclonedds-cpp \
      ros-jazzy-pinocchio \
      ros-jazzy-rosbag2-storage-mcap \
    && rm -rf /var/lib/apt/lists/*

# :SP: the exact Python pins from requirements.txt; ids_replica reads the PLC with pymodbus
COPY requirements.txt /tmp/requirements.txt
RUN pip3 install --no-cache-dir --break-system-packages -r /tmp/requirements.txt

# :SP: create the dev user with sudo, prepare /ws for the mounted workspace and source ROS in every shell
RUN if id -u ubuntu >/dev/null 2>&1; then userdel -r ubuntu; fi \
    && groupadd --gid ${USER_GID} ${USERNAME} \
    && useradd -m -s /bin/bash --uid ${USER_UID} --gid ${USER_GID} ${USERNAME} \
    && echo "${USERNAME} ALL=(root) NOPASSWD:ALL" > /etc/sudoers.d/${USERNAME} \
    && chmod 0440 /etc/sudoers.d/${USERNAME} \
    && mkdir -p /ws/src /ws/build /ws/install /ws/log /ws/data \
    && chown -R ${USERNAME}:${USERNAME} /ws \
    && echo "source /opt/ros/jazzy/setup.bash" >> /home/${USERNAME}/.bashrc \
    && echo "[ -f /ws/install/setup.bash ] && source /ws/install/setup.bash" >> /home/${USERNAME}/.bashrc

# :SP: every command runs with ROS sourced (see entrypoint.sh)
COPY .devcontainer/entrypoint.sh /entrypoint.sh
RUN chmod +x /entrypoint.sh

# :SP: run as the dev user in /ws
ENV DEBIAN_FRONTEND=dialog
USER ${USERNAME}
WORKDIR /ws
ENTRYPOINT ["/entrypoint.sh"]
CMD ["bash"]
