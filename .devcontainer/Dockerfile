FROM ros:lyrical-ros-base@sha256:122a787d0eb7e1b2c18370e35ef394332db5c11d242bea6f05f2b2911e26b04d

SHELL ["/bin/bash", "-c"]

RUN apt-get update \
    && apt-get install -y --no-install-recommends \
        python3-colcon-common-extensions \
        python3-jsonschema \
        python3-pip \
        python3-pytest \
        ros-dev-tools \
        ros-lyrical-launch-testing-ament-cmake \
        ros-lyrical-rmw-cyclonedds-cpp \
        ros-lyrical-robot-state-publisher \
        ros-lyrical-ros-gz \
        ros-lyrical-xacro \
        sudo \
    && rm -rf /var/lib/apt/lists/*

# Pin the RMW explicitly so development, CI and the future robot image do not
# depend on a changing ROS default. Cyclone DDS is stable for this local,
# multi-process graph and avoids Fast DDS shared-memory stalls in Docker Desktop.
ENV RMW_IMPLEMENTATION=rmw_cyclonedds_cpp

RUN useradd --create-home --shell /bin/bash galileo \
    && echo 'galileo ALL=(root) NOPASSWD:ALL' > /etc/sudoers.d/galileo \
    && chmod 0440 /etc/sudoers.d/galileo

WORKDIR /workspace
USER galileo

CMD ["bash"]
