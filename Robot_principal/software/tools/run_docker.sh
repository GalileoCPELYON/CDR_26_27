#!/usr/bin/env bash
# Run the galileo-ros dev container with the workspace bind-mounted and, when
# a display is available, X11 forwarded so `gui:=true` can open the Gazebo
# client (see docs/status.md — gui:=false headless remains the tested path).
#
# Usage: software/tools/run_docker.sh [command...]
#   software/tools/run_docker.sh                 # interactive shell
#   software/tools/run_docker.sh ros2 launch galileo_sim_bringup robot.launch.py gui:=true
set -euo pipefail

# Robot project root (Robot_principal/ since the PAMI joined the repository).
cd "$(dirname "$0")/../.."

IMAGE=galileo-ros
DOCKER_ARGS=(--rm -it -v "$PWD:/workspace" -w /workspace)

case "$(uname -s)" in
  Linux)
    if [ -n "${DISPLAY:-}" ] && [ -d /tmp/.X11-unix ]; then
      # Best effort: let the container's X11 client through. Harmless if X
      # isn't reachable (SSH session, CI) since the launch still works with
      # gui:=false.
      xhost +local:docker >/dev/null 2>&1 || true
      DOCKER_ARGS+=(-e "DISPLAY=$DISPLAY" -v /tmp/.X11-unix:/tmp/.X11-unix)
      # Mesa otherwise picks up the host GPU through the X server's DRI3,
      # and a virtual GPU (VirtualBox SVGA3D) leaves Gazebo's ogre2 viewport
      # black. llvmpipe always renders; on a host with a real GPU, run with
      # LIBGL_ALWAYS_SOFTWARE=0 to trade that safety for speed.
      DOCKER_ARGS+=(-e "LIBGL_ALWAYS_SOFTWARE=${LIBGL_ALWAYS_SOFTWARE:-1}")
    else
      echo "software/tools/run_docker.sh: no DISPLAY, GUI (gui:=true) will not work" >&2
    fi
    ;;
  Darwin)
    # XQuartz forwards over TCP, not a socket mount. One-time host setup:
    # start XQuartz, enable "Allow connections from network clients" in its
    # preferences, then run `xhost +localhost` before this script.
    echo "software/tools/run_docker.sh: macOS detected — XQuartz must be running with" >&2
    echo "  'Allow connections from network clients' enabled, and" >&2
    echo "  'xhost +localhost' run once, or the GUI will fail to open." >&2
    DOCKER_ARGS+=(-e "DISPLAY=host.docker.internal:0")
    ;;
  *)
    echo "software/tools/run_docker.sh: unrecognized OS $(uname -s), no GUI forwarding" >&2
    ;;
esac

exec docker run "${DOCKER_ARGS[@]}" "$IMAGE" "$@"
