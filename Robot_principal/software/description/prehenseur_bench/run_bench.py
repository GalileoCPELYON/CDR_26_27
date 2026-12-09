"""Essais du préhenseur mécanique dans Gazebo, sans rendu (dans le conteneur galileo-ci).

    python3 run_bench.py [prise|mur|porte|tout]

Pour chaque scénario : écrit un monde (table, une pile de carrière de trois pierres, le robot
de model/), lance `gz sim -s`, le pont ros_gz et joue la séquence en temps simulé. Chaque
étape commande les articulations en rampe. Tenaille : la mâchoire est un coulisseau dont
l'effort est borné au serrage du servo (15,7 N) ; les biellettes suivent l'avance mesurée
(le parallélogramme). Écrit dans out/ :
<scénario>.csv (temps, articulations, pierres) et <scénario>.json (instantanés et verdicts).

Hypothèses : pierre de 0,1 kg (comme stone.sdf), frottement carton/table 0,5, EVA/carton 0,8.
Variables : BENCH_MODEL (model par défaut, model_butees pour la proposition de butées de
export_bench.py --butees), BENCH_OUT (dossier des résultats, out par défaut), BENCH_GUI (ouvre
la fenêtre Gazebo, joue la séquence 20 s après, attend qu'on la ferme).
"""

from __future__ import annotations

import json
import math
import os
import subprocess
import sys
import threading
import time

import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64
from tf2_msgs.msg import TFMessage

from kinematics import Chain

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, os.environ.get('BENCH_OUT', 'out'))
GUI = bool(os.environ.get('BENCH_GUI'))            # fenêtre Gazebo (affichage transmis au conteneur)
GUI_DELAY = 20.0                                   # temps laissé à la fenêtre pour s'ouvrir (s)
MODEL = os.environ.get('BENCH_MODEL', 'model')     # model, ou model_butees (export_bench --butees)
CHAIN = Chain(os.path.join(HERE, MODEL))
STONE = (0.110, 0.320, 0.110)            # x (profondeur), y (longueur), z
STONE_MASS, OVERLAP = 0.1, 0.0005
PILE_FRONT = 0.350                       # face avant de la pile, hors de portée du pont à plat au départ
GRIP_FACE = 0.12387
JOINTS = ['drive_x', 'drive_y', 'drive_yaw', 'head_lift', 'head_roll', 'bridge', 'finger',
          'left_carriage', 'left_clamp', 'left_drive_link', 'left_idle_link',
          'right_carriage', 'right_clamp', 'right_drive_link', 'right_idle_link']
L_REF = 0.200
LINK = 0.028                             # entraxe des biellettes de la tenaille


def clamp(phi_deg: float) -> float:
    """Avance de la mâchoire pour un angle de biellette (consigne du servo)."""
    return LINK * math.sin(math.radians(phi_deg))


def phi(y: float) -> float:
    """Angle de biellette (degrés) pour une avance mesurée de la mâchoire."""
    return math.degrees(math.asin(max(-1.0, min(1.0, y / LINK))))


def stone_sdf(name: str, x: float, level: int) -> str:
    sx, sy, sz = STONE
    m = STONE_MASS
    z = (level + 1) * (sz - OVERLAP) - sz / 2
    return f"""
    <model name="{name}">
      <pose>{x} 0 {z} 0 0 0</pose>
      <link name="link">
        <inertial><mass>{m}</mass><inertia>
          <ixx>{m * (sy * sy + sz * sz) / 12}</ixx><iyy>{m * (sx * sx + sz * sz) / 12}</iyy>
          <izz>{m * (sx * sx + sy * sy) / 12}</izz><ixy>0</ixy><ixz>0</ixz><iyz>0</iyz>
        </inertia></inertial>
        <collision name="c"><geometry><box><size>{sx} {sy} {sz}</size></box></geometry>
          <surface><friction><ode><mu>0.5</mu><mu2>0.5</mu2></ode></friction></surface></collision>
        <visual name="v"><geometry><box><size>{sx} {sy} {sz}</size></box></geometry>
          <material><diffuse>0.78 0.66 0.48 1</diffuse></material></visual>
      </link>
      <plugin filename="gz-sim-pose-publisher-system" name="gz::sim::systems::PosePublisher">
        <publish_link_pose>false</publish_link_pose><publish_model_pose>true</publish_model_pose>
        <use_pose_vector_msg>true</use_pose_vector_msg><update_frequency>50</update_frequency>
      </plugin>
    </model>"""


def world_sdf() -> str:
    x = PILE_FRONT + STONE[0] / 2
    stones = ''.join(stone_sdf(f'S{k + 1}', x, k) for k in range(3))
    return f"""<?xml version="1.0"?>
<sdf version="1.10">
  <world name="bench">
    <physics name="1ms" type="ignored"><max_step_size>0.001</max_step_size>
      <real_time_factor>1</real_time_factor><real_time_update_rate>1000</real_time_update_rate></physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <gravity>0 0 -9.81</gravity>
    <light type="directional" name="sun"><direction>-0.5 0.1 -0.9</direction></light>
    <model name="table"><static>true</static><link name="link">
      <collision name="c"><geometry><plane><normal>0 0 1</normal><size>4 4</size></plane></geometry>
        <surface><friction><ode><mu>0.5</mu><mu2>0.5</mu2></ode></friction></surface></collision>
      <visual name="v"><geometry><plane><normal>0 0 1</normal><size>4 4</size></plane></geometry>
        <material><diffuse>0.35 0.5 0.35 1</diffuse></material></visual></link></model>
    <include><uri>model://{MODEL}</uri><name>galileo_prehenseur</name></include>{stones}
  </world>
</sdf>
"""


def quat_rpy(q) -> tuple[float, float, float]:
    x, y, z, w = q.x, q.y, q.z, q.w
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return roll, pitch, yaw


def rot(q):
    x, y, z, w = q
    return [[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]


class Bench(Node):
    def __init__(self) -> None:
        super().__init__('prehenseur_bench', parameter_overrides=[
            Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        self.pub = {j: self.create_publisher(Float64, f'/bench/{j}', 10) for j in JOINTS}
        self.cmd = {j: 0.0 for j in JOINTS}
        self.start = {}                  # poses des pierres avant l'approche
        self.q: dict[str, float] = {}
        self.eff: dict[str, float] = {}
        self.poses: dict[str, tuple] = {}
        self.sim = 0.0
        self.lock = threading.Lock()
        # file d'un message : toujours la dernière mesure, jamais un arriéré
        self.create_subscription(Clock, '/clock', self._on_clock, 1)
        self.create_subscription(JointState, '/bench/joint_state', self._on_joints, 1)
        for name in ('S1', 'S2', 'S3'):
            self.create_subscription(TFMessage, f'/bench/pose/{name}', self._on_poses, 1)
        self.rows: list[list] = []
        self.snaps: dict[str, dict] = {}
        self.checks: list[dict] = []
        self.create_timer(0.01, self._on_tick)          # 100 Hz : suiveurs et journal

    def _on_clock(self, msg: Clock) -> None:
        self.sim = msg.clock.sec + msg.clock.nanosec * 1e-9

    def _on_joints(self, msg: JointState) -> None:
        with self.lock:
            for n, p in zip(msg.name, msg.position):
                self.q[n.removesuffix('_joint')] = p
            for n, e in zip(msg.name, msg.effort):
                self.eff[n.removesuffix('_joint')] = e

    def _on_poses(self, msg: TFMessage) -> None:
        with self.lock:
            for t in msg.transforms:
                name = t.child_frame_id.replace('::', '/').split('/')[-1]
                tr, r = t.transform.translation, t.transform.rotation
                self.poses[name] = (tr.x, tr.y, tr.z, r.x, r.y, r.z, r.w)

    def _on_tick(self) -> None:
        with self.lock:
            for side in ('left', 'right'):
                y = self.q.get(f'{side}_clamp')
                if y is not None:
                    a = math.radians(phi(y))
                    self.cmd[f'{side}_drive_link'] = a
                    self.cmd[f'{side}_idle_link'] = a
            for j, v in self.cmd.items():
                self.pub[j].publish(Float64(data=float(v)))
            if self.sim and (not self.rows or self.sim - self.rows[-1][0] >= 0.05):
                row = [round(self.sim, 3)] + [round(self.q.get(j, float('nan')), 5) for j in JOINTS]
                for s in ('S1', 'S2', 'S3'):
                    row += [round(v, 5) for v in self.poses.get(s, (float('nan'),) * 7)]
                self.rows.append(row)

    # ------------------------------------------------------------------ séquence
    def wait(self, dt: float) -> None:
        end = self.sim + dt
        while self.sim < end:
            time.sleep(0.002)

    def move(self, dt: float, **targets: float) -> None:
        """Consignes vers targets en dt secondes simulées, profil en cosinus : vitesse nulle aux
        deux bouts, accélération bornée (pi² d / 2 dt²), comme la rampe de la carte moteurs."""
        start = {j: self.cmd[j] for j in targets}
        t0 = self.sim
        while True:
            f = min(1.0, (self.sim - t0) / dt) if dt > 0 else 1.0
            g = 0.5 - 0.5 * math.cos(math.pi * f)
            with self.lock:
                for j, v in targets.items():
                    self.cmd[j] = start[j] + (v - start[j]) * g
            if f >= 1.0:
                break
            time.sleep(0.002)

    def forward(self, dt: float, d: float, **others: float) -> None:
        yaw = self.cmd['drive_yaw']
        self.move(dt, drive_x=self.cmd['drive_x'] + d * math.cos(yaw),
                  drive_y=self.cmd['drive_y'] + d * math.sin(yaw), **others)

    def stone(self, s: str):
        with self.lock:
            return self.poses.get(s)

    def link(self, name: str):
        """Pose mesurée d'un corps du robot dans le monde (cinématique directe des articulations
        mesurées ; Gazebo ne publie la pose d'un lien que par rapport à son parent)."""
        with self.lock:
            q = dict(self.q)
        return CHAIN.pose(q, name)

    def snap(self, label: str) -> None:
        with self.lock:
            self.snaps[label] = {
                't': round(self.sim, 3),
                'joints': {j: round(self.q.get(j, float('nan')), 5) for j in JOINTS},
                'effort': {j: round(self.eff.get(j, float('nan')), 4) for j in JOINTS},
                'stones': {s: [round(v, 5) for v in self.poses.get(s, ())] for s in ('S1', 'S2', 'S3')},
            }
        self.get_logger().info(f'[{self.sim:7.2f} s] {label}')

    def check(self, name: str, ok: bool, value) -> None:
        self.checks.append({'check': name, 'ok': bool(ok), 'value': value})
        self.get_logger().info(f'  {"OK " if ok else "ÉCHEC"} {name} : {value}')


def rel_to(frame, p):
    """Position et matrice de p dans le repère frame (poses x y z qx qy qz qw)."""
    rf, rp = rot(frame[3:]), rot(p[3:])
    d = [p[i] - frame[i] for i in range(3)]
    local = [sum(rf[k][i] * d[k] for k in range(3)) for i in range(3)]
    m = [[sum(rf[k][i] * rp[k][j] for k in range(3)) for j in range(3)] for i in range(3)]
    return local, m


def angle_between(m1, m2) -> float:
    tr = sum(m1[k][i] * m2[k][i] for i in range(3) for k in range(3))
    return math.degrees(math.acos(max(-1.0, min(1.0, (tr - 1) / 2))))


def stack_report(b: Bench) -> dict:
    s = [b.stone(k) for k in ('S1', 'S2', 'S3')]
    xy = max(math.dist(s[i][:2], s[j][:2]) for i in range(3) for j in range(i + 1, 3))
    yaws = [quat_rpy(type('q', (), dict(zip('xyzw', p[3:])))())[2] for p in s]
    tilt = max(abs(v) for p in s for v in quat_rpy(type('q', (), dict(zip('xyzw', p[3:])))())[:2])
    return {'ecart_xy_mm': round(xy * 1000, 1),
            'ecart_lacet_deg': round(math.degrees(max(yaws) - min(yaws)), 2),
            'inclinaison_max_deg': round(math.degrees(tilt), 2),
            'hauteurs_mm': [round(p[2] * 1000, 1) for p in s]}


def initial(b: Bench) -> None:
    b.move(0.01, left_carriage=-0.001, right_carriage=-0.001, bridge=math.radians(90))
    b.wait(1.5)
    b.snap('départ')


def approach(b: Bench, push: float = 0.002) -> None:
    """Approche de la pile : vite jusqu'à 30 mm, puis au contact à 30 mm/s, push d'appui."""
    gap = PILE_FRONT - GRIP_FACE - b.cmd['drive_x']
    b.forward(1.5, gap - 0.030)
    b.forward(1.2, 0.030 + push)


def close(b: Bench) -> None:
    """Serrage : consigne à 22°, le servo pousse à son calage jusqu'au contact (≈ 16°)."""
    b.move(0.4, left_clamp=clamp(22), right_clamp=clamp(22))
    b.wait(0.6)


def grab(b: Bench) -> None:
    """Prise d'une pile entière : tenailles sorties, pile en butée sur la tête, serrage."""
    initial(b)
    # pont relevé et doigt fermé, le doigt dépasse de 25 mm devant la face de prise (à 320–335 mm
    # du sol) et pousse S3 hors de la pile avant que la tête ne touche : doigt ouvert pour le mur
    b.move(1.2, left_carriage=0.098, right_carriage=0.098, finger=math.radians(100))
    b.snap('tenailles sorties, doigt ouvert')
    b.start = {k: b.stone(k) for k in ('S1', 'S2', 'S3')}
    approach(b)
    b.wait(0.3)
    b.snap('pile en butée sur la tête')
    b.move(0.3, left_carriage=0.118, right_carriage=0.118)
    close(b)
    b.snap('serrage')
    angles = [phi(b.q['left_clamp']), phi(b.q['right_clamp'])]
    b.check('biellettes calées sur la pile avant 22° (pierres serrées)',
            all(10 < p < 21.5 for p in angles), [round(p, 2) for p in angles])


def grip(b: Bench) -> None:
    """Prise : la pile serrée suit le robot qui recule de 0,10 m, tirée par les seules tenailles
    contre son frottement sur la table (1,5 N pour 0,3 kg)."""
    grab(b)
    base0 = b.link('base')
    rel0 = {k: rel_to(base0, b.stone(k)) for k in ('S1', 'S2', 'S3')}
    b.forward(1.5, -0.10)
    b.wait(0.3)
    b.snap('recul de 0,10 m')
    base1 = b.link('base')
    slip = {k: round(1000 * math.dist(rel0[k][0], rel_to(base1, b.stone(k))[0]), 1)
            for k in ('S1', 'S2', 'S3')}
    b.check('pile tirée par les tenailles (glissement < 5 mm)', max(slip.values()) < 5, slip)


def wall(b: Bench) -> None:
    """Mur : prise, transport en glissant, quart de tour, pose."""
    grab(b)
    base0 = b.link('base')
    rel0 = {k: rel_to(base0, b.stone(k)) for k in ('S1', 'S2', 'S3')}
    b.forward(2.0, 0.30)
    b.move(2.0, drive_yaw=math.radians(90))
    b.forward(1.5, 0.20)
    b.wait(0.3)
    b.snap('transport (0,30 m, quart de tour, 0,20 m)')
    base1 = b.link('base')
    slip = {}
    for k in ('S1', 'S2', 'S3'):
        p1, m1 = rel_to(base1, b.stone(k))
        p0, m0 = rel0[k]
        slip[k] = [round(math.dist(p0, p1) * 1000, 1), round(angle_between(m0, m1), 2)]
    b.check('pierres tenues pendant le transport (glissement < 5 mm, < 2°)',
            all(v[0] < 5 and v[1] < 2 for v in slip.values()), slip)
    b.move(0.4, left_clamp=0.0, right_clamp=0.0)
    b.wait(0.4)
    b.forward(1.2, -0.15, left_carriage=-0.001, right_carriage=-0.001)
    b.wait(1.0)
    b.snap('mur posé, robot reculé')
    rep = stack_report(b)
    b.check('mur debout et aligné (écart < 5 mm, lacet < 2°, inclinaison < 2°)',
            rep['ecart_xy_mm'] < 5 and rep['ecart_lacet_deg'] < 2 and rep['inclinaison_max_deg'] < 2, rep)
    moved = math.dist(b.start['S1'][:2], b.stone('S1')[:2])
    b.check('pile déplacée avec le robot', moved > 0.3, round(moved, 3))


def door(b: Bench) -> None:
    """Pilier de porte : la tête prend S3 (pont dessus, doigt derrière), la lève, la dresse, la pose."""
    initial(b)
    top = 3 * (STONE[2] - OVERLAP)
    lift_on = top - 0.008 - L_REF                    # pont (dessous L + 8) posé sur S3
    # Doigt ouvert et pont à plat, le doigt et son moyeu (axe à FAR + 10,5) descendent de 3 à
    # 8 mm sous le plan de contact (maillages de la CAO) : à hauteur de prise, ils accrochent S3
    # pendant l'approche. La tête arrive 12 mm plus haut, s'arrête au contact (S3 seule touchée
    # par le patin : un appui la ferait glisser sur S2), puis descend sur S3 une fois serrée.
    b.move(1.5, left_carriage=0.098, right_carriage=0.098, bridge=0.0, finger=math.radians(100),
           head_lift=lift_on + 0.012)
    b.snap('tête 12 mm au-dessus de S3, pont à plat, doigt ouvert')
    approach(b, push=0.0005)
    b.wait(0.3)
    b.move(0.3, left_carriage=0.118, right_carriage=0.118)
    close(b)
    b.move(0.6, head_lift=lift_on)
    b.move(0.6, finger=-0.1)
    b.wait(0.5)
    b.snap('S3 prise : pont dessus, doigt derrière')
    b.check('doigt au contact de S3 (calé avant −0,1 rad)', b.q['finger'] > -0.08,
            round(math.degrees(b.q['finger']), 2))
    b.move(0.4, left_clamp=0.0, right_clamp=0.0)
    b.wait(0.3)
    b.move(0.3, head_lift=lift_on + 0.003)
    b.forward(1.5, -0.15, left_carriage=-0.001, right_carriage=-0.001)
    b.wait(0.3)
    b.snap('S3 levée de 3 mm, robot reculé')
    s3 = b.stone('S3')
    b.check('S3 suit la tête (au-dessus de S2)', s3[2] > 2.5 * STONE[2], round(s3[2], 4))
    head0 = b.link('head_roll')
    g0 = rel_to(head0, s3)
    lowest = [1.0]
    pillar = 0.160 + 0.008 - L_REF

    def roll_watch():
        while not done[0]:
            p = b.stone('S3')
            if p:
                r = rot(p[3:])
                corners = [p[2] + sum(r[2][k] * c[k] for k in range(3))
                           for c in [(sx, sy, sz) for sx in (-.055, .055) for sy in (-.16, .16) for sz in (-.055, .055)]]
                lowest[0] = min(lowest[0], min(corners))
            time.sleep(0.01)
    done = [False]
    threading.Thread(target=roll_watch, daemon=True).start()
    b.move(2.5, head_roll=math.radians(90), head_lift=pillar)
    b.wait(0.5)
    done[0] = True
    b.snap('roulis +90° : S3 debout')
    g1 = rel_to(b.link('head_roll'), b.stone('S3'))
    b.check('S3 tenue pendant le roulis (dans la tête : < 3 mm, < 3°)',
            math.dist(g0[0], g1[0]) < 0.003 and angle_between(g0[1], g1[1]) < 3,
            [round(math.dist(g0[0], g1[0]) * 1000, 1), round(angle_between(g0[1], g1[1]), 2)])
    b.check('S3 ne touche pas la table pendant le roulis', lowest[0] > 0.0, round(lowest[0], 4))
    b.forward(1.0, 0.10)
    b.move(0.6, head_lift=pillar - 0.010)
    b.move(0.6, finger=math.radians(100))
    b.wait(0.3)
    b.forward(1.2, -0.15)
    b.move(1.0, head_roll=0.0, head_lift=0.0)
    b.wait(1.0)
    b.snap('pilier posé, tête dégagée')
    p = b.stone('S3')
    r = rot(p[3:])
    upright = math.degrees(math.acos(min(1.0, abs(r[2][1]))))
    b.check('S3 debout sur la table (long axe vertical à < 3°, centre à 160 mm)',
            upright < 3 and abs(p[2] - 0.160) < 0.006, [round(upright, 2), round(p[2], 4)])
    rep = stack_report(b)
    b.check('S1 et S2 restées en place', abs(rep['hauteurs_mm'][0] - 54.8) < 3
            and abs(rep['hauteurs_mm'][1] - 164.3) < 3, rep['hauteurs_mm'][:2])


SCENARIOS = {'prise': grip, 'mur': wall, 'porte': door}


def run(name: str) -> dict:
    os.makedirs(OUT, exist_ok=True)
    world = os.path.join(OUT, f'{name}.sdf')
    with open(world, 'w', encoding='utf-8') as f:
        f.write(world_sdf())
    env = dict(os.environ, GZ_SIM_RESOURCE_PATH=HERE)
    gz = subprocess.Popen(['gz', 'sim', '-s', '-r', '-v', '2', world], env=env)
    gui = subprocess.Popen(['gz', 'sim', '-g', '-v', '1'], env=env) if GUI else None
    bridges = ['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
               '/world/bench/model/galileo_prehenseur/joint_state@sensor_msgs/msg/JointState[gz.msgs.Model']
    bridges += [f'/model/{s}/pose@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V' for s in ('S1', 'S2', 'S3')]
    bridges += [f'/bench/{j}@std_msgs/msg/Float64]gz.msgs.Double' for j in JOINTS]
    remap = ['--ros-args', '-r', '/world/bench/model/galileo_prehenseur/joint_state:=/bench/joint_state']
    for s in ('S1', 'S2', 'S3'):
        remap += ['-r', f'/model/{s}/pose:=/bench/pose/{s}']
    bridge = subprocess.Popen(['ros2', 'run', 'ros_gz_bridge', 'parameter_bridge', *bridges, *remap])
    b = Bench()
    ex = MultiThreadedExecutor()
    ex.add_node(b)
    threading.Thread(target=ex.spin, daemon=True).start()
    t0 = time.time()
    while not (b.sim > 0.2 and b.q and all(b.stone(s) for s in ('S1', 'S2', 'S3'))):
        if time.time() - t0 > 60:
            raise RuntimeError(f'pas de données de Gazebo : liens {sorted(b.poses)}, articulations {sorted(b.q)}')
        time.sleep(0.1)
    if gui:
        b.get_logger().info(f'fenêtre Gazebo : séquence dans {GUI_DELAY:.0f} s')
        time.sleep(GUI_DELAY)
    try:
        SCENARIOS[name](b)
    except Exception as exc:  # noqa: BLE001 - le verdict doit sortir quoi qu'il arrive
        b.check('scénario mené au bout', False, repr(exc))
    finally:
        result = {'scenario': name, 'snaps': b.snaps, 'checks': b.checks}
        with open(os.path.join(OUT, f'{name}.json'), 'w', encoding='utf-8') as f:
            json.dump(result, f, ensure_ascii=False, indent=1)
        with open(os.path.join(OUT, f'{name}.csv'), 'w', encoding='utf-8') as f:
            head = ['t', *JOINTS] + [f'{s}_{c}' for s in ('S1', 'S2', 'S3') for c in ('x', 'y', 'z', 'qx', 'qy', 'qz', 'qw')]
            f.write(','.join(head) + '\n')
            for row in b.rows:
                f.write(','.join(map(str, row)) + '\n')
        if gui:
            b.get_logger().info('fermer la fenêtre Gazebo pour continuer')
            gui.wait()
        ex.shutdown()
        b.destroy_node()
        bridge.terminate()
        gz.terminate()
        for p in (bridge, gz):
            try:
                p.wait(10)
            except subprocess.TimeoutExpired:
                p.kill()
    return result


def main() -> None:
    names = list(SCENARIOS) if len(sys.argv) < 2 or sys.argv[1] == 'tout' else [sys.argv[1]]
    rclpy.init()
    failed = 0
    for n in names:
        r = run(n)
        failed += sum(not c['ok'] for c in r['checks'])
    rclpy.shutdown()
    print(f'{failed} contrôle(s) en échec')
    sys.exit(1 if failed else 0)


if __name__ == '__main__':
    main()
