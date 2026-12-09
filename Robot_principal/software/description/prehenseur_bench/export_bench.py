"""Banc Gazebo du préhenseur mécanique (tête + tenailles), depuis l'extraction sw2robot de ROBOT.

    py software/description/prehenseur_bench/export_bench.py [dossier_extraction]

Dossier par défaut : %TEMP%\\sw2robot\\output\\ROBOT (sw2robot-web, Open… → mechanical\\ROBOT.SLDASM).
Python avec numpy, trimesh et pyyaml ; pas besoin de SolidWorks ni de sw2robot.

sw2robot fournit les maillages et la pose de chaque pièce telle qu'enregistrée dans ROBOT (pièces
mobiles du préhenseur à leur position de référence, mechanical/prehenseur/source/geo.py). Son
analyse automatique des contraintes ne tient pas ici (base prise sur un chariot de tenaille,
ascenseur et chariots vus bloqués, parallélogrammes en boucles) : l'arbre cinématique est donc
posé ici, par corps, avec les pivots de geo.py. Écrit dans ce dossier :

- model/model.sdf, model/model.config : le robot, un corps par groupe de pièces qui bougent
  ensemble, masses et inerties des pièces cumulées ; collisions en boîtes sur les faces qui
  touchent les pierres (patins, pont, doigt, mâchoires) et un bloc pour le châssis ;
- model/meshes/<corps>.glb : les visuels, les pièces du corps dans son repère.
- avec --butees, model_butees/model.sdf : le même robot et deux butées proposées sur le châssis
  (STOPS), maillages lus dans model/.

Le banc ne touche pas à la simulation du robot (galileo_description garde la pince à ventouses,
ADR-068 à 076) : il sert à juger la mécanique avant toute ADR.
"""

from __future__ import annotations

import math
import os
import sys
import xml.etree.ElementTree as ET

import numpy as np
import trimesh

HERE = os.path.dirname(os.path.abspath(__file__))
MODEL = os.path.join(HERE, 'model')
sys.path.insert(0, os.path.join(HERE, '..', '..', '..', 'mechanical', 'prehenseur', 'source'))
import geo as G  # noqa: E402

DEFAULT = os.path.join(os.environ.get('LOCALAPPDATA', ''), 'Temp', 'sw2robot', 'output', 'ROBOT')
P = 'prehenseur_1__'

# ROBOT (X gauche, Y haut, Z avant, mm) -> modèle (x avant, y gauche, z haut, m), origine au sol.
M = np.array([[0.0, 0.0, 1.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]])


def pt(x: float, y: float, z: float) -> np.ndarray:
    """Point du repère ROBOT (mm) dans le repère du modèle (m)."""
    return M @ np.array([x, y, z]) / 1000.0


# Corps mobiles : liens de l'extraction qu'ils portent (le reste va sur la base). La racine de
# l'URDF de sw2robot (base_link) est le chariot de la tenaille droite.
BODIES = {
    'head_carriage': ['tete_chariot_1'],
    'head_roll': ['tete_roulis_1', 'palonnier_sts3032_1', 'tete_bielle_pont_1'],
    'bridge': ['tete_pont_1'],
    'finger': ['tete_doigt_1'],
    'left_carriage': ['tenaille_gauche_chariot_1'],
    'left_drive_link': ['tenaille_biellette_motrice_1', 'palonnier_sts3032_2'],
    'left_idle_link': ['tenaille_biellette_1'],
    'left_jaw': ['tenaille_gauche_bras_1'],
    'right_carriage': ['base_link'],
    'right_drive_link': ['tenaille_biellette_motrice_2', 'palonnier_sts3032_3'],
    'right_idle_link': ['tenaille_biellette_2'],
    'right_jaw': ['tenaille_droite_bras_1'],
}
L0 = G.L_REF
ROLL = pt(0.0, L0, G.HORN)                                   # axe de roulis (suivant x)
HINGE = pt(0.0, L0 + G.HINGE_DY, G.HINGE_Z)                  # charnière du pont (suivant y)
FINGER = pt(0.0, L0 + 9.5, G.FG_Z)                           # axe du doigt (suivant y)
SIDE = {'left': 1.0, 'right': -1.0}


# Articulations : nom -> (type, parent, enfant, pivot, axe, borne basse, borne haute, effort, vitesse)
# Butées un peu au-delà des positions de départ et de travail : DART laisse collée une liaison
# commandée en vitesse qui part exactement de sa butée.
# Valeurs articulaires : ascenseur = L - L_REF (m) ; roulis (rad) ; pont 0 à plat, + relevé ;
# doigt 0 serré (au contact d'une pierre de 110), + ouvert, négatif = presse la pierre ;
# chariot = xc (m, bout avant du chariot) ; coulisseau = avance de la mâchoire vers la pile (m).
JOINTS = {
    # le robot roule sur la table : x, y et lacet pilotés comme le ferait la carte moteurs
    'drive_x': ('prismatic', 'world', 'drive_x', np.zeros(3), (1, 0, 0), -3.0, 3.0, 400.0, 1.0),
    'drive_y': ('prismatic', 'drive_x', 'drive_y', np.zeros(3), (0, 1, 0), -3.0, 3.0, 400.0, 1.0),
    'drive_yaw': ('revolute', 'drive_y', 'base', np.zeros(3), (0, 0, 1), -7.0, 7.0, 200.0, 6.0),
    'head_lift': ('prismatic', 'base', 'head_carriage', ROLL, (0, 0, 1),
                  (G.L_MIN - L0) / 1000, (G.L_MAX - L0) / 1000, 50.0, 0.15),
    'head_roll': ('revolute', 'head_carriage', 'head_roll', ROLL, (1, 0, 0),
                  -math.pi, math.pi, 2.0, 4.0),
    'bridge': ('revolute', 'head_roll', 'bridge', HINGE, (0, -1, 0),
               -0.02, math.radians(92), 0.44, 6.0),
    'finger': ('revolute', 'bridge', 'finger', FINGER, (0, -1, 0),
               -0.15, math.radians(102), 0.44, 6.0),
}
# HYPOTHÈSE : chariot de tenaille tenu par le N20 et sa courroie GT2 (poulie 20 dents, r 6,4 mm) ;
# un N20 réduit 1:100 à 1:150 cale vers 0,2–0,3 N·m, soit 30 à 45 N sur la courroie, et son
# réducteur ne se laisse pas reculer. Avec 8 N, la pile repoussait un chariot dans le quart de tour.
CARRIAGE_HOLD = 30.0
for side, sx in SIDE.items():
    JOINTS[f'{side}_carriage'] = ('prismatic', 'base', f'{side}_carriage', pt(sx * 172.0, 110.0, 0.0),
                                  (1, 0, 0), G.XC_MIN / 1000, G.XC_MAX / 1000, CARRIAGE_HOLD, 0.2)
    # Parallélogramme : la mâchoire translate vers l'intérieur de y = 28 sin(phi) en reculant de
    # 28 (1 - cos phi), 1 mm au serrage. Modélisé par un coulisseau (effort borné au serrage du
    # STS3032 : 0,44 N·m sur 28 mm, soit 15,7 N) ; le recul de 1 mm est négligé (un suiveur le
    # faisait frotter contre la pile serrée) ; les biellettes suivent phi, sans effort transmis
    # (visuels). Le banc commande le coulisseau, le pilote en déduit les biellettes.
    b1 = pt(sx * G.LINK_X[0], 80.0, G.LINK_B_Z)
    JOINTS[f'{side}_clamp'] = ('prismatic', f'{side}_carriage', f'{side}_jaw', b1, (0, -sx, 0),
                               -0.0005, 0.0145, 0.44 / 0.028, 0.06)
    for k, body in ((0, 'drive_link'), (1, 'idle_link')):
        JOINTS[f'{side}_{body}'] = ('revolute', f'{side}_carriage', f'{side}_{body}',
                                    pt(sx * G.LINK_X[k], 80.0, G.LINK_A_Z), (0, 0, -sx),
                                    -0.02, math.radians(32), 1.0, 8.0)

# Collisions, boîtes du repère ROBOT (X0, X1, Y0, Y1, Z0, Z1 en mm), à la pose de référence.
STONE_FACE = G.GRIP                                          # patin de la tête : Z 123,87


def halves(box: tuple, axis: int) -> list:
    """Un patin en deux moitiés suivant axis (0 X, 1 Y, 2 Z). DART ne donne qu'un point de contact
    par paire de boîtes et aucun frottement de torsion : une pierre pincée entre deux patins
    pivoterait librement autour de la ligne qui les joint. Deux moitiés donnent deux points au
    quart de la largeur, soit le couple de frottement d'un patin à pression uniforme."""
    lo, hi = box[2 * axis], box[2 * axis + 1]
    mid = (lo + hi) / 2
    out = []
    for a, b in ((lo, mid), (mid, hi)):
        h = list(box)
        h[2 * axis], h[2 * axis + 1] = a, b
        out.append(tuple(h))
    return out


COLLISIONS = {
    'base': [(-165.0, 165.0, 10.0, 330.0, -113.0, 110.7)],
    'head_roll': [*halves((-15.0, 15.0, L0 - 12, L0 + 6, G.FL_Z1, STONE_FACE), 0),
                  (-G.FL_X, G.FL_X, L0 + G.FL_DY0, L0 + G.FL_DY1, G.FL_Z0, G.FL_Z1)],
    'bridge': [(-G.BR_X, G.BR_X, L0 + G.BR_DY0, L0 + G.BR_DY1, G.HINGE_Z + 2.0, 234.37)],
    'finger': [*halves((-G.FG_X, G.FG_X, L0 - 14, L0 + 5, G.FAR, G.FAR + 3.0), 0),
               (-G.FG_X, G.FG_X, L0 - 16, L0 + 9.5, G.FAR + 3.0, G.FG_Z + 4.5)],
}
# PROPOSITION, absente de la CAO (`--butees`) : la tête (L 200) ne touche que les pierres 2 et 3 ;
# la pierre du bas a 13 mm de vide jusqu'au châssis (Z 110,7) et ne tient que par les tenailles.
# Deux butées fixes sur le châssis, à la face de prise, à hauteur de la pierre du bas, hors de la
# course de la tête (|X| > 40) et des tenailles (|X| < 150).
STOPS = [(sx * 40.0, sx * 150.0, 20.0, 90.0, 110.7, STONE_FACE) for sx in (-1.0, 1.0)]
for side, sx in SIDE.items():
    boxes = [(176.5, 180.5, 10.0, 326.0, 14.0, 108.0)]           # mâchoire alu
    for y0, y1 in ((20, 90), (136, 206), (240, 310)):
        boxes += halves((167.5, 176.5, y0, y1, 14.0, 108.0), 2)
    COLLISIONS[f'{side}_jaw'] = [(min(sx * a, sx * b), max(sx * a, sx * b), y0, y1, z0, z1)
                                 for a, b, y0, y1, z0, z1 in boxes]
# frottement des patins (EVA sur carton, hypothèse) et du reste
MU = {'head_roll': 0.8, 'bridge': 0.5, 'finger': 0.8, 'left_jaw': 0.8, 'right_jaw': 0.8, 'base': 0.3}


def rpy(r: float, p: float, y: float) -> np.ndarray:
    cr, sr, cp, sp, cy, sy = (math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y),
                              math.sin(y))
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def tf(el: ET.Element | None) -> np.ndarray:
    t = np.eye(4)
    if el is not None:
        t[:3, :3] = rpy(*map(float, (el.get('rpy') or '0 0 0').split()))
        t[:3, 3] = list(map(float, (el.get('xyz') or '0 0 0').split()))
    return t


class Extraction:
    """L'URDF de sw2robot à la pose de la CAO : repère racine = repère ROBOT (m)."""

    def __init__(self, folder: str) -> None:
        self.folder = folder
        root = ET.parse(os.path.join(folder, 'urdf', 'ROBOT.urdf')).getroot()
        self.links = {link.get('name'): link for link in root.findall('link')}
        self.joints = {j.find('child').get('link'): j for j in root.findall('joint')}
        self._w: dict[str, np.ndarray] = {}

    def world(self, link: str) -> np.ndarray:
        if link not in self._w:
            j = self.joints.get(link)
            self._w[link] = np.eye(4) if j is None else (
                self.world(j.find('parent').get('link')) @ tf(j.find('origin')))
        return self._w[link]

    def meshes(self, link: str):
        for v in self.links[link].findall('visual'):
            name = v.find('geometry/mesh').get('filename')
            path = os.path.normpath(os.path.join(self.folder, 'urdf', name)) + '.glb'
            yield path, self.world(link) @ tf(v.find('origin'))

    def inertial(self, link: str):
        el = self.links[link].find('inertial')
        if el is None:
            return None
        t = self.world(link) @ tf(el.find('origin'))
        i = el.find('inertia')
        tensor = np.array([[float(i.get('ixx')), float(i.get('ixy')), float(i.get('ixz'))],
                           [float(i.get('ixy')), float(i.get('iyy')), float(i.get('iyz'))],
                           [float(i.get('ixz')), float(i.get('iyz')), float(i.get('izz'))]])
        return float(el.find('mass').get('value')), t, tensor


def to_model(t: np.ndarray) -> np.ndarray:
    """Transformée du repère ROBOT (m) vers le repère du modèle."""
    out = np.eye(4)
    out[:3, :3] = M @ t[:3, :3]
    out[:3, 3] = M @ t[:3, 3]
    return out


def fmt(v) -> str:
    return ' '.join(f'{x:.6g}' if abs(x) > 1e-12 else '0' for x in v)


def origins() -> dict[str, np.ndarray]:
    """Origine de chaque corps dans le modèle (axes du modèle) : le pivot de son articulation."""
    out = {}
    for _, (_, _, child, pivot, *_rest) in JOINTS.items():
        out[child] = pivot
    return out


def main() -> None:
    args = [a for a in sys.argv[1:] if a != '--butees']
    if '--butees' in sys.argv:
        global MODEL
        MODEL = MODEL + '_butees'
        COLLISIONS['base'] += [(min(x0, x1), max(x0, x1), *rest) for x0, x1, *rest in STOPS]
    ext = Extraction(args[0] if args else DEFAULT)
    owner = {}
    for body, links in BODIES.items():
        for link in links:
            name = link if link == 'base_link' else P + link
            if name not in ext.links:
                raise SystemExit(f'lien absent de l\'extraction : {name}')
            owner[name] = body
    for link in ext.links:
        owner.setdefault(link, 'base')
    org = origins()
    butees = MODEL.endswith('_butees')    # mêmes pièces : maillages lus dans model/
    os.makedirs(MODEL if butees else os.path.join(MODEL, 'meshes'), exist_ok=True)

    sdf = ET.Element('sdf', version='1.10')
    model = ET.SubElement(sdf, 'model', name='galileo_prehenseur')
    ET.SubElement(model, 'self_collide').text = 'false'
    total = 0.0
    for body in ['drive_x', 'drive_y', 'base', *BODIES]:
        links = [k for k, v in owner.items() if v == body]
        o = org[body]
        if not links:                     # étages du roulage et coulisseaux : sans pièce
            link_el = ET.SubElement(model, 'link', name=body)
            ET.SubElement(link_el, 'pose').text = fmt([*o, 0, 0, 0])
            inertial = ET.SubElement(link_el, 'inertial')
            ET.SubElement(inertial, 'mass').text = '0.5' if body.startswith('drive') else '0.01'
            ie = ET.SubElement(inertial, 'inertia')
            for tag in ('ixx', 'iyy', 'izz'):
                ET.SubElement(ie, tag).text = '0.01' if body.startswith('drive') else '1e-5'
            continue
        # visuels : un maillage par corps, dans son repère
        parts = []
        for link in links:
            for path, t in ext.meshes(link):
                scene = trimesh.load(path, force='scene')
                for g in scene.dump():
                    g = g.copy()
                    tm = to_model(t)
                    tm[:3, 3] -= o
                    g.apply_transform(tm)
                    parts.append(g)
        if not butees:
            trimesh.Scene(parts).export(os.path.join(MODEL, 'meshes', f'{body}.glb'))
        # masse, centre et inertie cumulés, dans le repère du corps
        mass, first, second = 0.0, np.zeros(3), np.zeros((3, 3))
        for link in links:
            got = ext.inertial(link)
            if got is None:
                continue
            m, t, tensor = got
            tm = to_model(t)
            c = tm[:3, 3] - o
            r = tm[:3, :3]
            mass += m
            first += m * c
            second += r @ tensor @ r.T + m * (np.dot(c, c) * np.eye(3) - np.outer(c, c))
        mass = max(mass, 1e-3)
        com = first / mass
        inertia = second - mass * (np.dot(com, com) * np.eye(3) - np.outer(com, com))
        inertia = (inertia + inertia.T) / 2 + np.eye(3) * 1e-6
        total += mass

        link_el = ET.SubElement(model, 'link', name=body)
        ET.SubElement(link_el, 'pose').text = fmt([*o, 0, 0, 0])
        inertial = ET.SubElement(link_el, 'inertial')
        ET.SubElement(inertial, 'pose').text = fmt([*com, 0, 0, 0])
        ET.SubElement(inertial, 'mass').text = f'{mass:.6g}'
        ie = ET.SubElement(inertial, 'inertia')
        for tag, (a, b) in zip(('ixx', 'ixy', 'ixz', 'iyy', 'iyz', 'izz'),
                               ((0, 0), (0, 1), (0, 2), (1, 1), (1, 2), (2, 2))):
            ET.SubElement(ie, tag).text = f'{inertia[a, b]:.6g}'
        vis = ET.SubElement(link_el, 'visual', name='visual')
        ET.SubElement(ET.SubElement(ET.SubElement(vis, 'geometry'), 'mesh'), 'uri').text = \
            f'model://model/meshes/{body}.glb' if butees else f'meshes/{body}.glb'
        for n, (x0, x1, y0, y1, z0, z1) in enumerate(COLLISIONS.get(body, [])):
            lo, hi = pt(x0, y0, z0), pt(x1, y1, z1)
            col = ET.SubElement(link_el, 'collision', name=f'box_{n}')
            ET.SubElement(col, 'pose').text = fmt([*((lo + hi) / 2 - o), 0, 0, 0])
            ET.SubElement(ET.SubElement(ET.SubElement(col, 'geometry'), 'box'), 'size').text = \
                fmt(np.abs(hi - lo))
            surface = ET.SubElement(col, 'surface')
            ode = ET.SubElement(ET.SubElement(surface, 'friction'), 'ode')
            ET.SubElement(ode, 'mu').text = f'{MU.get(body, 0.5):g}'
            ET.SubElement(ode, 'mu2').text = f'{MU.get(body, 0.5):g}'
        print(f'{body:18s} {len(links):3d} pièces {mass:7.3f} kg')

    for name, (kind, parent, child, pivot, axis, lo, hi, effort, vel) in JOINTS.items():
        j = ET.SubElement(model, 'joint', name=f'{name}_joint', type=kind)
        ET.SubElement(j, 'parent').text = parent
        ET.SubElement(j, 'child').text = child
        ax = ET.SubElement(j, 'axis')
        ET.SubElement(ax, 'xyz', expressed_in='__model__').text = fmt(axis)
        lim = ET.SubElement(ax, 'limit')
        for tag, val in (('lower', lo), ('upper', hi), ('effort', effort), ('velocity', vel)):
            ET.SubElement(lim, tag).text = f'{val:.6g}'
        ET.SubElement(ET.SubElement(ax, 'dynamics'), 'damping').text = '0.02'
        # suivi en vitesse (comme galileo_description) : DART borne l'effort à <effort>, le
        # couple ou la force de calage de l'actionneur
        pl = ET.SubElement(model, 'plugin', filename='gz-sim-joint-position-controller-system',
                           name='gz::sim::systems::JointPositionController')
        for tag, val in (('joint_name', f'{name}_joint'), ('topic', f'/bench/{name}'),
                         ('use_velocity_commands', 'true'), ('p_gain', '20'),
                         ('cmd_max', f'{vel:g}'), ('cmd_min', f'{-vel:g}')):
            ET.SubElement(pl, tag).text = val
    ET.SubElement(model, 'plugin', filename='gz-sim-joint-state-publisher-system',
                  name='gz::sim::systems::JointStatePublisher')

    ET.indent(sdf, space='  ')
    with open(os.path.join(MODEL, 'model.sdf'), 'w', encoding='utf-8') as out:
        out.write('<?xml version="1.0"?>\n<!-- Généré par export_bench.py depuis l\'extraction '
                  'sw2robot de ROBOT : ne pas éditer. -->\n')
        out.write(ET.tostring(sdf, encoding='unicode') + '\n')
    with open(os.path.join(MODEL, 'model.config'), 'w', encoding='utf-8') as out:
        out.write('<?xml version="1.0"?>\n<model><name>galileo_prehenseur</name><version>1.0</version>'
                  '<sdf version="1.10">model.sdf</sdf><description>Robot principal avec le '
                  'préhenseur mécanique (banc)</description></model>\n')
    print(f'masse totale {total:.3f} kg -> {MODEL}')


if __name__ == '__main__':
    main()
