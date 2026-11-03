#!/usr/bin/env python3
# Copyright 2026 Équipe Galileo
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
"""
Turn the STEP export of mechanical/ROBOT.SLDASM into the URDF visual meshes.

Each part goes to the link that carries it, one STL per link and material,
expressed in that link's frame. The frames come from robot.yaml, as the xacro
places them: a mesh moves with its link, never with a value of its own. The
only pose taken from the CAD is the height of the lift, read on the gripper
plate, which the lift link frame removes.

    python3 generate_meshes.py ROBOT.step \
        ../../ros2_ws/src/galileo_config/config/robot.yaml \
        ../../ros2_ws/src/galileo_description/meshes
"""

import argparse
import os
from typing import Dict, List, Tuple

import fast_simplification
import numpy as np
from OCP.BRep import BRep_Tool
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.IFSelect import IFSelect_RetDone
from OCP.STEPCAFControl import STEPCAFControl_Reader
from OCP.TCollection import TCollection_ExtendedString
from OCP.TDataStd import TDataStd_Name
from OCP.TDF import TDF_ChildIterator, TDF_Label
from OCP.TDocStd import TDocStd_Document
from OCP.TopAbs import TopAbs_FACE, TopAbs_REVERSED
from OCP.TopExp import TopExp_Explorer
from OCP.TopLoc import TopLoc_Location
from OCP.TopoDS import TopoDS
from OCP.XCAFDoc import XCAFDoc_DocumentTool
import trimesh
import yaml

# Chordal and angular tessellation tolerances (mm, rad), then a face budget
# per mesh: enough for RViz and the Gazebo GUI, light for the sensors.
DEFLECTION = 0.15
ANGLE = 0.35
MAX_FACES = 8000

# Part name prefix -> (link, material); ``side`` links take the sign of y.
PARTS: List[Tuple[str, str, str]] = [
    ('banebots_moyeu', 'side:wheel', 'metal'),
    ('banebots_roue', 'side:wheel', 'tyre'),
    ('encodeur_support_mgn12', 'side:odometry_wheel', 'printed'),
    ('omron', 'side:odometry_wheel', 'dark'),
    ('roue_odometrie', 'side:odometry_wheel', 'printed'),
    ('joint_odometrie', 'side:odometry_wheel', 'dark'),
    ('mgn12c_chariot', 'side:odometry_wheel', 'metal'),
    ('soutien_profile_horizontal', 'lift', 'printed'),
    ('support_dynamixel', 'lift', 'printed'),
    ('profile_2020_180', 'lift', 'dark'),
    ('mgn9h_chariot', 'lift', 'metal'),
    ('ax12_corps', 'lift', 'dark'),
    ('ventouse_ascenseur_structure', 'gripper_plate', 'printed'),
    ('A081', 'gripper_plate', 'cup'),
    ('B012', 'gripper_plate', 'metal'),
    ('ax12_roue', 'gripper_plate', 'metal'),
    ('pompe', 'gripper_plate', 'dark'),
    ('chassis_base', 'base_link', 'aluminium'),
    ('support_patin', 'base_link', 'printed'),
    ('patins', 'base_link', 'printed'),
    ('moteur_berceau', 'base_link', 'printed'),
    ('encodeur_portique', 'base_link', 'printed'),
    ('stepper', 'base_link', 'metal'),
    ('entretoise', 'base_link', 'metal'),
    ('ressort', 'base_link', 'metal'),
    ('mgn9_rail', 'base_link', 'metal'),
    ('mgn12_rail', 'base_link', 'metal'),
    ('profile_2020_330', 'base_link', 'dark'),
    ('servo42d', 'base_link', 'dark'),
    ('microswitch', 'base_link', 'dark'),
]


def _name(label: TDF_Label) -> str:
    attribute = TDataStd_Name()
    if label.FindAttribute(TDataStd_Name.GetID_s(), attribute):
        return attribute.Get().ToExtString()
    return ''


def read_parts(path: str) -> List[Tuple[str, np.ndarray, np.ndarray]]:
    """Return every part of the STEP assembly: name, vertices (mm), triangles."""
    document = TDocStd_Document(TCollection_ExtendedString('step'))
    reader = STEPCAFControl_Reader()
    reader.SetNameMode(True)
    if reader.ReadFile(path) != IFSelect_RetDone or not reader.Transfer(document):
        raise SystemExit(f'cannot read {path}')
    tool = XCAFDoc_DocumentTool.ShapeTool_s(document.Main())
    parts: List[Tuple[str, np.ndarray, np.ndarray]] = []

    def walk(label: TDF_Label, location: TopLoc_Location) -> None:
        if tool.IsReference_s(label):
            referred = TDF_Label()
            tool.GetReferredShape_s(label, referred)
            walk(referred, location.Multiplied(tool.GetLocation_s(label)))
        elif tool.IsAssembly_s(label):
            children = TDF_ChildIterator(label, False)
            while children.More():
                if tool.IsComponent_s(children.Value()):
                    walk(children.Value(), location)
                children.Next()
        else:
            shape = tool.GetShape_s(label).Moved(location)
            BRepMesh_IncrementalMesh(shape, DEFLECTION, False, ANGLE, True)
            vertices: List[Tuple[float, float, float]] = []
            triangles: List[Tuple[int, int, int]] = []
            faces = TopExp_Explorer(shape, TopAbs_FACE)
            while faces.More():
                face = TopoDS.Face(faces.Current())
                face_location = TopLoc_Location()
                mesh = BRep_Tool.Triangulation_s(face, face_location)
                if mesh is not None:
                    transform = face_location.Transformation()
                    offset = len(vertices)
                    for index in range(1, mesh.NbNodes() + 1):
                        point = mesh.Node(index).Transformed(transform)
                        vertices.append((point.X(), point.Y(), point.Z()))
                    reversed_face = face.Orientation() == TopAbs_REVERSED
                    for index in range(1, mesh.NbTriangles() + 1):
                        a, b, c = mesh.Triangle(index).Get()
                        if reversed_face:
                            b, c = c, b
                        triangles.append((offset + a - 1, offset + b - 1, offset + c - 1))
                faces.Next()
            if triangles:
                parts.append((_name(label), np.array(vertices), np.array(triangles)))

    roots = TDF_ChildIterator(tool.Label(), False)
    while roots.More():
        if tool.IsFree_s(roots.Value()) and tool.IsShape_s(roots.Value()):
            walk(roots.Value(), TopLoc_Location())
        roots.Next()
    return parts


def to_ros(vertices: np.ndarray) -> np.ndarray:
    """ROBOT.SLDASM (mm, Y up, Z forward, X left) to base_footprint (m)."""
    return np.c_[vertices[:, 2], vertices[:, 0], vertices[:, 1]] / 1000.0


def classify(name: str, centre: np.ndarray) -> Tuple[str, str]:
    for prefix, link, material in PARTS:
        if name.startswith(prefix):
            if link.startswith('side:'):
                link = ('left_' if centre[1] > 0.0 else 'right_') + link[len('side:'):]
            return link, material
    raise SystemExit(f'part {name!r} belongs to no link: add it to PARTS')


def frames(robot: Dict, plate_centre_z: float) -> Dict[str, np.ndarray]:
    """Return each link origin in base_footprint, the robot as the CAD poses it."""
    wheel_radius = robot['drive']['wheel_radius']
    wheels = robot['drive']['wheel_separation'] / 2.0
    odometry = robot['odometry']['wheel_separation'] / 2.0
    odometry_radius = robot['odometry']['wheel_diameter'] / 2.0
    gripper = robot['gripper']
    face = robot['footprint']['front_contact_offset']
    return {name: np.array(origin) for name, origin in {
        'base_link': (0.0, 0.0, wheel_radius),
        'left_wheel': (0.0, wheels, wheel_radius),
        'right_wheel': (0.0, -wheels, wheel_radius),
        'left_odometry_wheel': (0.0, odometry, odometry_radius),
        'right_odometry_wheel': (0.0, -odometry, odometry_radius),
        # The lift link sits at the plate centre: the CAD lift height stays in
        # the mesh as no offset at all.
        'lift': (face - gripper['depth_x'] / 2.0, 0.0, plate_centre_z),
        'gripper_plate': (face - gripper['depth_x'], 0.0, plate_centre_z),
    }.items()}


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    parser.add_argument('step')
    parser.add_argument('robot_yaml')
    parser.add_argument('output')
    arguments = parser.parse_args()
    with open(arguments.robot_yaml, encoding='utf-8') as stream:
        robot = yaml.safe_load(stream)['robot']
    groups: Dict[Tuple[str, str], List[Tuple[np.ndarray, np.ndarray]]] = {}
    plate = None
    for name, vertices, triangles in read_parts(arguments.step):
        vertices = to_ros(vertices)
        link, material = classify(name, vertices.mean(axis=0))
        groups.setdefault((link, material), []).append((vertices, triangles))
        if name.startswith('ventouse_ascenseur_structure'):
            plate = vertices
    if plate is None:
        raise SystemExit('no gripper plate in the STEP file')
    origins = frames(robot, float((plate[:, 2].min() + plate[:, 2].max()) / 2.0))
    os.makedirs(arguments.output, exist_ok=True)
    for (link, material), items in sorted(groups.items()):
        offsets = np.cumsum([0] + [len(vertices) for vertices, _ in items[:-1]])
        mesh = trimesh.Trimesh(
            np.vstack([vertices for vertices, _ in items]) - origins[link],
            np.vstack([triangles + offset for (_, triangles), offset in zip(items, offsets)]))
        mesh.merge_vertices()
        if len(mesh.faces) > MAX_FACES:
            vertices, triangles = fast_simplification.simplify(
                mesh.vertices, mesh.faces, target_reduction=1.0 - MAX_FACES / len(mesh.faces))
            mesh = trimesh.Trimesh(vertices, triangles)
        path = os.path.join(arguments.output, f'{link}_{material}.stl')
        mesh.export(path)
        print(f'{path}: {len(mesh.faces)} faces')


if __name__ == '__main__':
    main()
