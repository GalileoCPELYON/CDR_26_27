# Firmware toolchain for software/firmware/ (STM32G473 motor board):
# host tests (GCC, GoogleTest fetched by CMake, ASan/UBSan, gcovr), ARM
# cross build and the Renode simulation of the real binary. No ROS here: the
# ROS workspace keeps its own container (.devcontainer/devcontainer.json).
FROM ubuntu:24.04

SHELL ["/bin/bash", "-c"]

RUN apt-get update \
    && apt-get install -y --no-install-recommends \
        build-essential \
        ca-certificates \
        cmake \
        gcc-arm-none-eabi \
        gcovr \
        gdb-multiarch \
        git \
        libicu74 \
        libnewlib-arm-none-eabi \
        ninja-build \
        python3 \
        python3-yaml \
        sudo \
        telnet \
        wget \
    && rm -rf /var/lib/apt/lists/*

# Renode, the portable .NET build, pinned by version and checksum.
ARG RENODE_VERSION=1.15.3
ARG RENODE_SHA256=34b032b181e802cfc3d7d6e77aa9d89bc4f5dd7c402f59dcc5bdf4cb1769da93
RUN wget -q -O /tmp/renode.tgz \
        "https://github.com/renode/renode/releases/download/v${RENODE_VERSION}/renode-${RENODE_VERSION}.linux-portable-dotnet.tar.gz" \
    && echo "${RENODE_SHA256}  /tmp/renode.tgz" | sha256sum -c - \
    && mkdir -p /opt/renode \
    && tar xzf /tmp/renode.tgz -C /opt/renode --strip-components=1 \
    && rm /tmp/renode.tgz
ENV PATH=/opt/renode:${PATH}

# The base image's "ubuntu" user (uid 1000) is the remote user; VS Code
# remaps its uid to the host's (updateRemoteUserUID).
RUN echo 'ubuntu ALL=(root) NOPASSWD:ALL' > /etc/sudoers.d/ubuntu \
    && chmod 0440 /etc/sudoers.d/ubuntu \
    && chown -R ubuntu:ubuntu /opt/renode

USER ubuntu
CMD ["bash"]
