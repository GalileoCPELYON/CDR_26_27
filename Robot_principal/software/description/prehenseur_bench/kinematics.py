"""Cinématique directe du modèle du banc (model/model.sdf) : pose de chaque corps dans le monde
depuis les valeurs articulaires. Les corps sont alignés sur le monde à la pose de référence ; chaque
corps a son origine au pivot de son articulation.

Gazebo ne publie la pose d'un lien que par rapport à son parent : le banc la calcule ici.
"""

from __future__ import annotations

import math
import os
import xml.etree.ElementTree as ET

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))


def axis_rot(axis, a):
    """Matrice de rotation d'angle a autour de axis."""
    k = np.asarray(axis, float) / np.linalg.norm(axis)
    kx = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + math.sin(a) * kx + (1 - math.cos(a)) * kx @ kx


def quat(q):
    """Matrice de rotation du quaternion (x, y, z, w)."""
    x, y, z, w = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def to_quat(m):
    """Quaternion (x, y, z, w) d'une matrice de rotation."""
    w = math.sqrt(max(0.0, 1 + m[0][0] + m[1][1] + m[2][2])) / 2
    x = math.copysign(math.sqrt(max(0.0, 1 + m[0][0] - m[1][1] - m[2][2])) / 2, m[2][1] - m[1][2])
    y = math.copysign(math.sqrt(max(0.0, 1 - m[0][0] + m[1][1] - m[2][2])) / 2, m[0][2] - m[2][0])
    z = math.copysign(math.sqrt(max(0.0, 1 - m[0][0] - m[1][1] + m[2][2])) / 2, m[1][0] - m[0][1])
    return x, y, z, w


class Chain:
    """Arbre articulé d'un model.sdf généré par export_bench.py."""

    def __init__(self, model_dir: str = os.path.join(HERE, 'model')) -> None:
        m = ET.parse(os.path.join(model_dir, 'model.sdf')).getroot().find('model')
        self.origin = {}
        for link in m.findall('link'):
            pose = link.find('pose')
            self.origin[link.get('name')] = np.array(
                list(map(float, pose.text.split()))[:3]) if pose is not None else np.zeros(3)
        self.joints = []
        for j in m.findall('joint'):
            axis = np.array(list(map(float, j.find('axis/xyz').text.split())))
            self.joints.append((j.get('name').removesuffix('_joint'), j.get('type'),
                                j.find('parent').text, j.find('child').text, axis))

    def poses(self, q: dict) -> dict:
        """Matrice 4 × 4 de chaque corps dans le monde pour les valeurs articulaires q."""
        world = {'world': np.eye(4)}
        org = dict(self.origin, world=np.zeros(3))
        for name, kind, parent, child, axis in self.joints:
            t = np.eye(4)
            t[:3, 3] = org[child] - org[parent]
            motion = np.eye(4)
            v = q.get(name, 0.0)
            if kind == 'prismatic':
                motion[:3, 3] = axis * v
            else:
                motion[:3, :3] = axis_rot(axis, v)
            world[child] = world[parent] @ t @ motion
        return world

    def pose(self, q: dict, body: str) -> tuple:
        """Pose (x, y, z, qx, qy, qz, qw) d'un corps dans le monde."""
        t = self.poses(q)[body]
        return (*t[:3, 3], *to_quat(t[:3, :3]))
