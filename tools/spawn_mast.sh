#!/usr/bin/env bash
# Pose un mât (cylindre statique, 4 cm de rayon, 40 cm de haut) sur la table
# simulée, pour voir le LiDAR le détecter. À lancer dans le conteneur, pendant
# un bringup `lidar:=true`, sans namespace.
#
# Usage : tools/spawn_mast.sh X Y [NOM]
#   tools/spawn_mast.sh 2.2 1.4          # un mât en (2,2 m ; 1,4 m)
#   tools/spawn_mast.sh 1.5 0.6 mat2     # un second, sous un autre nom
set -euo pipefail

if [ $# -lt 2 ]; then
  echo "usage: $0 X Y [NOM]" >&2
  exit 2
fi
x=$1
y=$2
name=${3:-mast}
geometry='<cylinder><radius>0.04</radius><length>0.4</length></cylinder>'
sdf="<sdf version=\"1.10\"><model name=\"${name}\"><static>true</static>\
<link name=\"link\"><collision name=\"collision\"><geometry>${geometry}</geometry>\
</collision><visual name=\"visual\"><geometry>${geometry}</geometry></visual>\
</link></model></sdf>"

exec ros2 run ros_gz_sim create -world table -string "$sdf" \
  -name "$name" -x "$x" -y "$y" -z 0.2
