"""Images des instantanés d'un essai : robot (maillages de model/) et pierres aux poses mesurées.

    py software/description/prehenseur_bench/render_bench.py out/mur.json [...]

Écrit out/<scénario>.png : une vue par instantané, ombrée, en perspective cavalière.
Python avec numpy, trimesh et matplotlib.
"""

from __future__ import annotations

import json
import math
import os
import sys

import matplotlib
import numpy as np
import trimesh

from kinematics import Chain, quat

matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.collections import PolyCollection  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
MODEL = os.path.join(HERE, 'model')
STONE = (0.110, 0.320, 0.110)
LIGHT = np.array([0.4, 0.3, 0.85]) / np.linalg.norm([0.4, 0.3, 0.85])


class Robot(Chain):
    """Arbre articulé et maillages de chaque corps."""

    def __init__(self) -> None:
        super().__init__(MODEL)
        self.mesh = {}
        for name in self.origin:
            path = os.path.join(MODEL, 'meshes', name + '.glb')
            if os.path.exists(path):
                self.mesh[name] = self._load(path)

    @staticmethod
    def _load(path):
        """Triangles et couleur de chaque pièce."""
        tris, cols = [], []
        for g in trimesh.load(path, force='scene').dump():
            c = np.array([0.55, 0.55, 0.58])
            try:
                c = np.asarray(g.visual.material.main_color[:3], float) / 255.0
            except AttributeError:
                try:
                    c = np.asarray(g.visual.face_colors[0][:3], float) / 255.0
                except (AttributeError, IndexError):
                    pass
            tris.append(g.vertices[g.faces])
            cols.append(np.repeat(c[None], len(g.faces), axis=0))
        return np.vstack(tris), np.vstack(cols)


def stone_tris(p):
    box = trimesh.creation.box(extents=STONE)
    r = quat(p[3:])
    v = box.vertices @ r.T + np.array(p[:3])
    return v[box.faces], np.repeat(np.array([[0.80, 0.66, 0.45]]), len(box.faces), axis=0)


def draw(ax, robot: Robot, snap: dict, title: str) -> None:
    world = robot.poses(snap['joints'])
    tris, cols = [], []
    for body, (t, c) in robot.mesh.items():
        w = world[body]
        tris.append(t @ w[:3, :3].T + w[:3, 3])
        cols.append(c)
    for p in snap['stones'].values():
        if len(p) == 7:
            t, c = stone_tris(p)
            tris.append(t)
            cols.append(c)
    t = np.vstack(tris)
    c = np.vstack(cols)
    n = np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0])
    n /= np.linalg.norm(n, axis=1)[:, None] + 1e-12
    shade = 0.45 + 0.55 * np.abs(n @ LIGHT)
    # vue de trois quarts, de l'avant gauche et d'en haut : caméra dans la direction eye
    az, el = math.radians(35), math.radians(25)
    eye = np.array([math.cos(el) * math.cos(az), math.cos(el) * math.sin(az), math.sin(el)])
    right = np.cross(-eye, [0.0, 0.0, 1.0])
    right /= np.linalg.norm(right)
    up = np.cross(right, -eye)
    u, v, d = t @ right, t @ up, t @ eye
    order = np.argsort(d.mean(axis=1))           # du plus loin au plus proche
    poly = np.stack([u, v], axis=-1)[order]
    ax.add_collection(PolyCollection(poly, facecolors=np.clip(c[order] * shade[order, None], 0, 1),
                                     edgecolors='none'))
    ax.set_xlim(poly[..., 0].min() - 0.02, poly[..., 0].max() + 0.02)
    ax.set_ylim(poly[..., 1].min() - 0.02, poly[..., 1].max() + 0.02)
    ax.set_aspect('equal')
    ax.axis('off')
    ax.set_title(title, fontsize=10)


def main() -> None:
    robot = Robot()
    for path in sys.argv[1:]:
        data = json.load(open(path, encoding='utf-8'))
        snaps = data['snaps']
        n = len(snaps)
        cols = 3
        rows = math.ceil(n / cols)
        fig, axes = plt.subplots(rows, cols, figsize=(6 * cols, 4.6 * rows))
        for ax in np.ravel(axes):
            ax.axis('off')
        for ax, (label, snap) in zip(np.ravel(axes), snaps.items()):
            draw(ax, robot, snap, f'{snap["t"]:.1f} s : {label}')
        ok = sum(c['ok'] for c in data['checks'])
        fig.suptitle(f'Banc Gazebo du préhenseur : {data["scenario"]} ({ok}/{len(data["checks"])} contrôles)')
        fig.tight_layout()
        out = os.path.splitext(path)[0] + '.png'
        fig.savefig(out, dpi=80)
        print(out)


if __name__ == '__main__':
    main()
