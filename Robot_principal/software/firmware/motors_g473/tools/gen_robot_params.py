#!/usr/bin/env python3
"""Generate robot_params.h from galileo_config/config/robot.yaml.

robot.yaml stays the single source of truth for the geometry and the motion
and docking profiles (conventions: "une seule source de vérité pour les
constantes", ADR-057); the firmware build turns the values it needs into a
header instead of copying them by hand.

Only the keys listed in WANTED are read. PyYAML is used when available; a
minimal parser for nested "key: scalar" mappings covers machines without it.
"""
import argparse
import sys

MOTION = (
    "v_max", "w_max", "v_min", "w_min", "k_lin", "k_ang", "linear_accel_max",
    "angular_accel_max", "translation_heading_w_max", "dist_tolerance",
    "angle_tolerance", "stall_window", "min_linear_progress", "min_angular_progress",
)
DOCKING = (
    "approach_speed", "contact_window", "contact_progress", "contact_margin",
    "max_approach", "max_contact_error", "max_heading_error", "switch_y", "trigger_reach",
    "switch_tolerance",
)
WANTED = {
    ("robot", "odometry", "wheel_diameter"): "ROBOT_ODOM_WHEEL_DIAMETER_M",
    ("robot", "odometry", "wheel_separation"): "ROBOT_ODOM_WHEEL_SEPARATION_M",
    ("robot", "odometry", "encoder_ticks_per_rev"): "ROBOT_ODOM_TICKS_PER_REV",
    ("robot", "drive", "wheel_radius"): "ROBOT_DRIVE_WHEEL_RADIUS_M",
    ("robot", "drive", "wheel_separation"): "ROBOT_DRIVE_WHEEL_SEPARATION_M",
    **{("robot", "motion", key): f"ROBOT_MOTION_{key.upper()}" for key in MOTION},
    **{("robot", "docking", key): f"ROBOT_DOCKING_{key.upper()}" for key in DOCKING},
    **{("robot", "gripper", "tof", key): f"ROBOT_TOF_{key.upper()}"
       for key in ("recess", "accuracy", "stop_distance")},
}


def minimal_yaml(text):
    root = {}
    stack = [(-1, root)]
    for raw in text.splitlines():
        line = raw.split("#", 1)[0].rstrip()
        if not line.strip() or line.lstrip().startswith("- "):
            continue
        indent = len(line) - len(line.lstrip())
        key, sep, value = line.strip().partition(":")
        if not sep:
            continue
        while stack and stack[-1][0] >= indent:
            stack.pop()
        parent = stack[-1][1]
        value = value.strip()
        if value == "":
            child = {}
            parent[key] = child
            stack.append((indent, child))
        else:
            parent[key] = value.strip("'\"")
    return root


def load(path):
    with open(path, encoding="utf-8") as f:
        text = f.read()
    try:
        import yaml  # noqa: PLC0415

        return yaml.safe_load(text)
    except ImportError:
        return minimal_yaml(text)


def lookup(tree, keys):
    node = tree
    for k in keys:
        if not isinstance(node, dict) or k not in node:
            raise KeyError("/".join(keys))
        node = node[k]
    return node


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("robot_yaml")
    ap.add_argument("output_header")
    args = ap.parse_args()

    tree = load(args.robot_yaml)
    lines = [
        "/* Generated from robot.yaml by tools/gen_robot_params.py. Do not edit. */",
        "#ifndef ROBOT_PARAMS_H",
        "#define ROBOT_PARAMS_H",
        "",
    ]
    for keys, macro in WANTED.items():
        try:
            value = float(lookup(tree, keys))
        except (KeyError, ValueError) as exc:
            sys.exit(f"robot.yaml: missing or invalid {exc}")
        if macro.endswith("_PER_REV"):
            if value != int(value) or value <= 0:
                sys.exit(f"robot.yaml: {'/'.join(keys)} must be a positive integer")
            lines.append(f"#define {macro} {int(value)}")
        else:
            if value <= 0:
                sys.exit(f"robot.yaml: {'/'.join(keys)} must be positive")
            lines.append(f"#define {macro} {value!r}f")
    lines += ["", "#endif", ""]
    content = "\n".join(lines)
    try:
        with open(args.output_header, encoding="utf-8") as f:
            if f.read() == content:
                return
    except FileNotFoundError:
        pass
    with open(args.output_header, "w", encoding="utf-8") as f:
        f.write(content)


if __name__ == "__main__":
    main()
