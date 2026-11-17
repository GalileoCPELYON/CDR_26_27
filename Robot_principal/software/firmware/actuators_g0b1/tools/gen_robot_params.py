#!/usr/bin/env python3
"""Generate robot_params.h of the actuator board from galileo_config/config/robot.yaml.

robot.yaml stays the single source of truth for the actuators (conventions:
"une seule source de vérité pour les constantes"): the strokes and speeds of
the lift and of the plate, which robot.gripper names, become a header
instead of being copied by hand. What only the board knows (steps per metre,
the servo's zero) lives in lib/core/include/core/board_config.h.
"""
import argparse
import math
import sys

import yaml

KEYS = ("min", "max", "speed", "tolerance")


def actuator(robot, role):
    name = robot["gripper"][role]
    values = robot["actuators"][name]
    out = {}
    for key in KEYS:
        value = float(values[key])
        if not math.isfinite(value):
            raise ValueError(f"robot.actuators.{name}.{key} is not finite")
        out[key] = value
    if not 0.0 <= out["min"] < out["max"] or out["speed"] <= 0.0 or out["tolerance"] <= 0.0:
        raise ValueError(f"robot.actuators.{name}: need 0 <= min < max, positive speed and tolerance")
    return name, out


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("robot_yaml")
    parser.add_argument("output")
    args = parser.parse_args()
    with open(args.robot_yaml, encoding="utf-8") as f:
        robot = yaml.safe_load(f)["robot"]
    lines = [
        "/* Generated from robot.yaml by tools/gen_robot_params.py: do not edit. */",
        "#ifndef ROBOT_PARAMS_H",
        "#define ROBOT_PARAMS_H",
        "",
    ]
    for role, prefix in (("lift", "ROBOT_LIFT"), ("plate", "ROBOT_PLATE")):
        name, values = actuator(robot, role)
        lines.append(f"/* robot.actuators.{name} (robot.gripper.{role}) */")
        for key in KEYS:
            lines.append(f"#define {prefix}_{key.upper()} {values[key]!r}f")
        lines.append("")
    circuits = [c for row in robot["gripper"]["rows"] for c in (row["left"], row["right"])]
    if len(circuits) != 6:
        raise ValueError("the actuator board carries six suction circuits, robot.gripper.rows names "
                         f"{len(circuits)}")
    lines.append("/* robot.gripper.rows, bottom to top, left then right: V1 to V6. */")
    lines.append(f"#define ROBOT_CIRCUITS {len(circuits)}")
    lines += ["", "#endif", ""]
    with open(args.output, "w", encoding="utf-8") as f:
        f.write("\n".join(lines))
    return 0


if __name__ == "__main__":
    sys.exit(main())
