#!/usr/bin/env bash
# Pose les robots adverses sur la table simulée (ADR-038), à la place des
# précédents : le LiDAR calculé les voit, la perception arrête le robot devant.
# À lancer dans le conteneur, pendant un bringup sans namespace.
#
# Usage : software/tools/place_opponents.sh [X Y]...
#   software/tools/place_opponents.sh 1.3 1.0            # un adversaire en (1,3 m ; 1,0 m)
#   software/tools/place_opponents.sh 1.3 1.0 2.2 0.6    # deux adversaires
#   software/tools/place_opponents.sh                    # plus aucun sur la table
set -euo pipefail

if [ $(($# % 2)) -ne 0 ]; then
  echo "usage: $0 [X Y]..." >&2
  exit 2
fi
poses=''
while [ $# -gt 0 ]; do
  poses="${poses:+$poses, }{position: {x: $1, y: $2}}"
  shift 2
done

exec ros2 topic pub --once -w 0 --qos-durability transient_local \
  --qos-reliability reliable /sim/opponents geometry_msgs/msg/PoseArray \
  "{poses: [$poses]}"
