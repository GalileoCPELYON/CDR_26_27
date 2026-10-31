FROM ros:lyrical-ros-base@sha256:122a787d0eb7e1b2c18370e35ef394332db5c11d242bea6f05f2b2911e26b04d

SHELL ["/bin/bash", "-c"]

RUN apt-get update \
    && apt-get install -y --no-install-recommends \
        iproute2 \
        python3-colcon-common-extensions \
        python3-jsonschema \
        python3-pip \
        python3-pytest \
        ros-dev-tools \
        ros-lyrical-behaviortree-cpp \
        ros-lyrical-launch-testing-ament-cmake \
        ros-lyrical-python-qt-binding \
        ros-lyrical-rmw-cyclonedds-cpp \
        ros-lyrical-robot-state-publisher \
        ros-lyrical-ros-gz-bridge \
        ros-lyrical-ros-gz-interfaces \
        ros-lyrical-ros-gz-sim \
        ros-lyrical-xacro \
        sudo \
    && rm -rf /var/lib/apt/lists/*

# Pin the RMW explicitly so development, CI and the future robot image do not
# depend on a changing ROS default. Cyclone DDS is stable for this local,
# multi-process graph and avoids Fast DDS shared-memory stalls in Docker Desktop.
ENV RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
# Loopback-only, unicast discovery: the whole graph lives on one machine.
COPY .devcontainer/cyclonedds.xml /etc/galileo/cyclonedds.xml
ENV CYCLONEDDS_URI=file:///etc/galileo/cyclonedds.xml

# Default to uid/gid 1000, the common first-user id on Linux hosts, so files
# created in the bind-mounted /workspace stay owned by the host user instead
# of drifting to a container-only id. Override with --build-arg on hosts
# where the developer's uid/gid differs (check with `id -u`/`id -g`).
# The base image ships a built-in "ubuntu" user that already holds uid/gid
# 1000 — displace whichever user/group currently owns the target ids before
# creating galileo, so useradd doesn't silently fall back to 1001+.
ARG USER_UID=1000
ARG USER_GID=1000

RUN existing_user="$(getent passwd "${USER_UID}" | cut -d: -f1)"; \
    if [ -n "${existing_user}" ]; then userdel -r "${existing_user}" 2>/dev/null || true; fi \
    && existing_group="$(getent group "${USER_GID}" | cut -d: -f1)"; \
    if [ -n "${existing_group}" ]; then groupdel "${existing_group}" 2>/dev/null || true; fi \
    && groupadd --gid "${USER_GID}" galileo \
    && useradd --create-home --shell /bin/bash --uid "${USER_UID}" --gid "${USER_GID}" galileo \
    && echo 'galileo ALL=(root) NOPASSWD:ALL' > /etc/sudoers.d/galileo \
    && chmod 0440 /etc/sudoers.d/galileo

WORKDIR /workspace
USER galileo

# Interactive shells (Dev Container terminals, software/tools/run_docker.sh) start with
# ROS and, once built, the workspace overlay already sourced. Ubuntu's .bashrc
# returns early for non-interactive shells, so CI's `bash -lc` keeps sourcing
# explicitly and never picks up a stale install/ by accident.
RUN printf '%s\n' \
        'source /opt/ros/lyrical/setup.bash' \
        'if [ -f /workspace/software/ros2_ws/install/setup.bash ]; then source /workspace/software/ros2_ws/install/setup.bash; fi' \
        >> /home/galileo/.bashrc

CMD ["bash"]
