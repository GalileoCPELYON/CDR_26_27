"""Exporte l'URDF de la CAO vers galileo_description (ROS 2 et Gazebo).

    python software/description/export_ros.py

À lancer avec un Python où sw2robot est installé (voir README.md), après toute
modification de ROBOT/ROBOT.joints.yaml ou une nouvelle extraction. Écrit, dans
software/ros2_ws/src/galileo_description :

- urdf/galileo_cad.urdf.xacro : les pièces de la CAO, une par lien, masses et
  inerties comprises. Seules les articulations de la base et de la pince
  restent mobiles (roues motrices, ascenseur, tiroir, plaque basse) : les
  autres (poulies, pignon du tiroir, leviers, odométrie) sont figées, faute de
  quoi Gazebo simulerait des corps de quelques grammes que rien ne pilote. Pas
  de collision venue des maillages : galileo.urdf.xacro pose des primitives,
  sauf sur les roues, la plaque basse et la tête du linteau, ajoutées ici
  parce qu'elles bougent avec leur lien.
- config/cad.yaml : les cotes de la CAO dont la simulation a besoin (ventouses,
  ToF, plaque basse, tête du linteau, butées), lues par galileo.urdf.xacro et
  par le lancement.
- meshes/cad/*.dae : les visuels.
"""

from __future__ import annotations

import math
import os
import shutil
import subprocess
import sys
import tempfile
import xml.etree.ElementTree as ET

import numpy as np
import trimesh
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
SOURCE = os.path.join(HERE, 'ROBOT')
TARGET = os.path.join(HERE, '..', 'ros2_ws', 'src', 'galileo_description')

# Articulations de la base et de la pince : elles seules restent mobiles.
MOVING = ('left_wheel_joint', 'right_wheel_joint', 'suction_lift_joint', 'suction_drawer_joint',
          'suction_plate_joint')
# Butées de Gazebo hors de la course commandable : DART ignore la consigne de
# vitesse d'une liaison posée sur sa butée (ADR-063). La course reste celle de
# la CAO pour tout le reste (limites de l'actionneur dans robot.yaml). Le
# tiroir garde ses butées mécaniques, 0,5 mm au-delà de la course (talon du
# chariot et butée d'indexage, mechanical/README.md).
STOP_MARGIN = {'suction_lift_joint': 0.005, 'suction_drawer_joint': 0.0005,
               'suction_plate_joint': 0.1}
# Frottement qui tient la liaison seule, comme le couple de maintien d'un
# moteur pas-à-pas ou d'un AX-12 : elle ne bouge pas avant la première consigne.
# Le tiroir n'a pas encore d'actionneur dans robot.yaml : il reste rentré.
FRICTION = {'suction_lift_joint': 10.0, 'suction_drawer_joint': 10.0, 'suction_plate_joint': 1.0}
TYRES = {'left_wheel': 'moteur_1__banebots_roue_2', 'right_wheel': 'moteur_2__banebots_roue_2'}
# La pince à tiroir (mechanical/pince_tiroir.md) : la plaque basse, sur l'AX-12
# du tiroir, porte les rangées basse et milieu ; la tête du linteau, fixe sur
# l'ascenseur, la rangée haute.
PLATE = 'suction_plate'
PLATE_BODY = ('ascenseur_module_ventouse_1__pince_tiroir_1__tiroir_1__plaque_basse_1__'
              'plaque_basse_structure_1')
HEAD = 'suction_head'
# Rayon des coins de la plaque basse (plaque_basse_structure, coins R20).
PLATE_CORNER = 0.02
ROWS = {'bottom': 'suction_plate_frame', 'middle': 'suction_plate_frame', 'top': 'suction_head_frame'}
TOFS = ('bottom_right', 'middle_right', 'top_right', 'bottom_left')


def rpy_matrix(r: float, p: float, y: float) -> np.ndarray:
    cr, sr, cp, sp, cy, sy = (math.cos(r), math.sin(r), math.cos(p), math.sin(p),
                              math.cos(y), math.sin(y))
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def matrix_rpy(m: np.ndarray) -> tuple[float, float, float]:
    pitch = math.asin(max(-1.0, min(1.0, -m[2, 0])))
    if abs(m[2, 0]) < 1.0 - 1e-9:
        return math.atan2(m[2, 1], m[2, 2]), pitch, math.atan2(m[1, 0], m[0, 0])
    return 0.0, pitch, math.atan2(-m[0, 1], m[1, 1])


def origin(element: ET.Element | None) -> np.ndarray:
    t = np.eye(4)
    if element is not None:
        t[:3, :3] = rpy_matrix(*map(float, (element.get('rpy') or '0 0 0').split()))
        t[:3, 3] = list(map(float, (element.get('xyz') or '0 0 0').split()))
    return t


def fmt(values) -> str:
    return ' '.join(f'{v:.6g}' if abs(v) > 1e-9 else '0' for v in values)


def export(tmp: str) -> str:
    package = os.path.join(tmp, 'ROBOT')
    shutil.copytree(SOURCE, package, ignore=shutil.ignore_patterns('*.glb', 'urdf'))
    subprocess.run(
        [sys.executable, '-m', 'sw2robot.exporter.build', package,
         '--config', os.path.join(package, 'ROBOT.joints.yaml'),
         '--ros2', '--ros-pkg-name', 'galileo_description', '--ros-urdf-name', 'galileo',
         '--ros-robot-name', 'galileo'],
        cwd=tmp, check=True)
    return os.path.join(tmp, 'galileo_description')


class Model:
    def __init__(self, urdf: str, meshes: str) -> None:
        self.tree = ET.parse(urdf)
        self.root = self.tree.getroot()
        self.meshes = meshes
        self.links = {link.get('name'): link for link in self.root.findall('link')}
        self.joints = {joint.find('child').get('link'): joint for joint in self.root.findall('joint')}
        self._world: dict[str, np.ndarray] = {}

    def world(self, link: str) -> np.ndarray:
        if link not in self._world:
            joint = self.joints.get(link)
            self._world[link] = np.eye(4) if joint is None else (
                self.world(joint.find('parent').get('link')) @ origin(joint.find('origin')))
        return self._world[link]

    def points(self, link: str) -> np.ndarray:
        """Return the vertices of a link's visuals in base_link."""
        found = [np.empty((0, 3))]
        for visual in self.links[link].findall('visual'):
            name = os.path.basename(visual.find('geometry/mesh').get('filename'))
            mesh = trimesh.load(os.path.join(self.meshes, name), force='mesh')
            t = self.world(link) @ origin(visual.find('origin'))
            found.append((t[:3, :3] @ np.asarray(mesh.vertices).T).T + t[:3, 3])
        return np.vstack(found)

    def bounds(self, link: str) -> tuple[np.ndarray, np.ndarray]:
        """Return a link's visual bounding box in base_link."""
        points = self.points(link)
        return points.min(axis=0), points.max(axis=0)

    def subtree(self, link: str) -> list[str]:
        """Return a link and every link it carries."""
        children = [child for child, joint in self.joints.items()
                    if joint.find('parent').get('link') == link]
        return [link] + [found for child in children for found in self.subtree(child)]


def copy_mesh(source: str, target: str) -> None:
    """
    Copy a visual mesh, its parts merged into one.

    The Ogre 1 renderer of the Gazebo client (galileo_simulation/gui) aborts
    on some meshes of several parts (MGN carriages: an inverted bounding box),
    while each part alone renders. One part, coloured as the largest.
    """
    scene = trimesh.load(source, force='scene')
    if len(scene.geometry) <= 1:
        shutil.copy(source, target)
        return
    parts = list(scene.dump())
    largest = max(parts, key=lambda part: part.area)
    merged = trimesh.util.concatenate(parts)
    merged.visual = trimesh.visual.TextureVisuals(material=largest.visual.material)
    with open(target, 'wb') as out:
        out.write(trimesh.exchange.dae.export_collada(merged))


def main() -> None:
    with tempfile.TemporaryDirectory() as tmp:
        package = export(tmp)
        model = Model(os.path.join(package, 'urdf', 'galileo.urdf'), os.path.join(package, 'meshes'))
        root = model.root

        for link in root.findall('link'):
            for collision in link.findall('collision'):
                link.remove(collision)

        # Lift, drawer and plate: value 0 of their actuator is the lower stop of the CAD.
        stops = {}
        for joint in root.findall('joint'):
            name = joint.get('name')
            if name not in MOVING:
                if joint.get('type') != 'fixed':
                    joint.set('type', 'fixed')
                    for tag in ('axis', 'limit', 'mimic', 'dynamics'):
                        for child in joint.findall(tag):
                            joint.remove(child)
                continue
            limit = joint.find('limit')
            if name in STOP_MARGIN:
                lower, upper = float(limit.get('lower')), float(limit.get('upper'))
                if joint.get('type') == 'prismatic' and abs(lower) > 1e-9:
                    # Extracted above its lower stop: move the joint's zero
                    # onto that stop, the child frames riding along.
                    pose = origin(joint.find('origin'))
                    axis = np.array(list(map(float, joint.find('axis').get('xyz').split())))
                    pose[:3, 3] += pose[:3, :3] @ axis * lower
                    joint.find('origin').set('xyz', fmt(pose[:3, 3]))
                    lower, upper = 0.0, upper - lower
                stops[name] = {'lower': lower, 'upper': upper}
                limit.set('lower', f'{lower - STOP_MARGIN[name]:.6g}')
                limit.set('upper', f'{upper + STOP_MARGIN[name]:.6g}')
            if name in FRICTION:
                ET.SubElement(joint, 'dynamics', friction=f'{FRICTION[name]:g}')

        for mesh in root.iter('mesh'):
            mesh.set('filename', mesh.get('filename').replace(
                'package://galileo_description/meshes', '${mesh_root}/cad'))

        # Drive wheels: a cylinder on the tyre, about the joint axis.
        wheels = {}
        for wheel, tyre in TYRES.items():
            low, high = model.bounds(tyre)
            centre = (low + high) / 2.0
            radius, width = (high[2] - low[2]) / 2.0, high[1] - low[1]
            local = np.linalg.inv(model.world(wheel)) @ np.append(centre, 1.0)
            axis = np.array(list(map(float, model.joints[wheel].find('axis').get('xyz').split())))
            # A cylinder lies along z: turn z onto the wheel axis.
            z = np.array([0.0, 0.0, 1.0])
            v, c = np.cross(z, axis), float(np.dot(z, axis))
            k = np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])
            turn = np.eye(3) + k + k @ k / (1.0 + c) if c > -1.0 else np.diag([1.0, -1.0, -1.0])
            collision = ET.SubElement(model.links[wheel], 'collision')
            ET.SubElement(collision, 'origin', xyz=fmt(local[:3]), rpy=fmt(matrix_rpy(turn)))
            geometry = ET.SubElement(collision, 'geometry')
            ET.SubElement(geometry, 'cylinder', radius=f'{radius:.6g}', length=f'{width:.6g}')
            wheels[wheel] = {'radius': float(radius), 'width': float(width)}

        # The frames of the gripper, on the AX-12 axis of the lower plate with
        # the lift down, the drawer in and the plate at 0, axes of base_link:
        # x out of the face, z up. suction_plate_frame turns and slides with the
        # lower plate, suction_head_frame rides the lift with the lintel head;
        # at rest they coincide, so cups and ToF read the same in either. Gazebo
        # keeps them as links of their own (galileo.urdf.xacro): the suction
        # cups, the ToF and the collisions are placed in them.
        plate = model.world(PLATE)
        frame = np.eye(4)
        frame[:3, 3] = plate[:3, 3]

        def local(point: np.ndarray) -> list[float]:
            return [round(float(v), 5) for v in point - frame[:3, 3]]

        cups = []
        for row, carrier in ROWS.items():
            cups.append({'frame': carrier, **{
                side: local(model.world(f'suction_cup_{row}_{side}')[:3, 3])
                for side in ('left', 'right')}})
        tofs = {name: local(model.world(f'gripper_tof_{name}')[:3, 3]) for name in TOFS}

        def face_box(body: str, rows: list[dict]) -> dict:
            """Bounding box of a body in the gripper frame, its front on the cup lips."""
            low, high = model.bounds(body)
            low, high = np.array(local(low)), np.array(local(high))
            high[0] = max(cup[side][0] for cup in rows for side in ('left', 'right'))
            return {'centre': [round(float(v), 5) for v in (low + high) / 2.0],
                    'size': [round(float(v), 5) for v in high - low]}

        plate_box = face_box(PLATE_BODY, [cup for cup in cups if cup['frame'] == 'suction_plate_frame'])
        head_box = face_box(HEAD,
                            [cup for cup in cups if cup['frame'] == 'suction_head_frame'])
        # How far the turning plate reaches from the AX-12 axis.
        swept = np.vstack([model.points(link) for link in model.subtree(PLATE)])
        reach = float(np.max(np.hypot(swept[:, 1] - frame[1, 3], swept[:, 2] - frame[2, 3])))
        # The rounded corners of the lower plate: a cross of two boxes, the
        # full width and the full height each without its corners, so that
        # the collision never sweeps wider than the plate when it turns.
        depth, width, height = plate_box['size']
        crossing = [[depth, width, height - 2.0 * PLATE_CORNER],
                    [depth, width - 2.0 * PLATE_CORNER, height]]

        def frame_link(name: str, parent: str, boxes: list[tuple[list[float], list[float]]]) -> None:
            link = ET.SubElement(root, 'link', name=name)
            inertial = ET.SubElement(link, 'inertial')
            ET.SubElement(inertial, 'mass', value='0.001')
            ET.SubElement(inertial, 'inertia', ixx='1e-7', ixy='0', ixz='0', iyy='1e-7', iyz='0',
                          izz='1e-7')
            for centre, size in boxes:
                collision = ET.SubElement(link, 'collision')
                ET.SubElement(collision, 'origin', xyz=fmt(centre), rpy='0 0 0')
                ET.SubElement(ET.SubElement(collision, 'geometry'), 'box', size=fmt(size))
            in_parent = np.linalg.inv(model.world(parent)) @ frame
            joint = ET.SubElement(root, 'joint', name=f'{name}_joint', type='fixed')
            ET.SubElement(joint, 'origin', xyz=fmt(in_parent[:3, 3]),
                          rpy=fmt(matrix_rpy(in_parent[:3, :3])))
            ET.SubElement(joint, 'parent', link=parent)
            ET.SubElement(joint, 'child', link=name)

        frame_link('suction_plate_frame', PLATE, [(plate_box['centre'], size) for size in crossing])
        frame_link('suction_head_frame', HEAD, [(head_box['centre'], head_box['size'])])

        data = {
            'joints': stops,
            'wheels': wheels,
            'plate': {'frame': 'suction_plate_frame', 'box': plate_box,
                      'corner': PLATE_CORNER, 'reach': round(reach, 5)},
            'head': {'frame': 'suction_head_frame', 'box': head_box},
            # Cup lips, bottom row first, each in the frame that carries it.
            'cups': cups,
            # The ToF at rest, in the plate frame: the top one rides the head,
            # which is where the plate frame stands with the drawer in and the
            # plate at 0, as on every approach (ADR-066).
            'tof': tofs,
        }

        root.set('name', 'galileo_cad')
        root.set('xmlns:xacro', 'http://www.ros.org/wiki/xacro')
        ET.indent(root, space='  ')
        header = ('<?xml version="1.0"?>\n<!-- Généré par software/description/export_ros.py '
                  'depuis la CAO : ne pas éditer. -->\n')

        urdf_dir = os.path.join(TARGET, 'urdf')
        mesh_dir = os.path.join(TARGET, 'meshes', 'cad')
        config_dir = os.path.join(TARGET, 'config')
        shutil.rmtree(mesh_dir, ignore_errors=True)
        os.makedirs(mesh_dir)
        os.makedirs(config_dir, exist_ok=True)
        used = {os.path.basename(m.get('filename')) for m in root.iter('mesh')}
        for name in sorted(used):
            copy_mesh(os.path.join(package, 'meshes', name), os.path.join(mesh_dir, name))
        with open(os.path.join(urdf_dir, 'galileo_cad.urdf.xacro'), 'w', encoding='utf-8') as out:
            out.write(header + ET.tostring(root, encoding='unicode') + '\n')
        with open(os.path.join(config_dir, 'cad.yaml'), 'w', encoding='utf-8') as out:
            out.write('# Généré par software/description/export_ros.py depuis la CAO : '
                      'ne pas éditer.\n')
            yaml.safe_dump(data, out, sort_keys=False, default_flow_style=None)
        print(f'{len(model.links) + 1} liens, {len(used)} maillages -> {os.path.normpath(TARGET)}')


if __name__ == '__main__':
    main()
