"""Essais du préhenseur mécanique dans Gazebo, sans rendu (dans le conteneur galileo-ci).

    python3 run_bench.py [prise|mur|porte|page_mur|page_porte|porte_rapide|prise_mur|tout]
    python3 run_bench.py balayage [page_porte|prise_mur|...]

Pour chaque scénario : écrit un monde (table, une pile de carrière de trois pierres, le robot
de model/), lance `gz sim -s`, le pont ros_gz et joue la séquence en temps simulé. Chaque
étape commande les articulations en rampe. Tenaille : la mâchoire est un coulisseau dont
l'effort est borné au serrage du servo (15,7 N) ; les biellettes suivent l'avance mesurée
(le parallélogramme). Écrit dans out/ :
<scénario>.csv (temps, articulations, pierres) et <scénario>.json (instantanés et verdicts).

page_mur et page_porte rejouent les séquences de la page 3D (mechanical/prehenseur_mecanique) :
une pierre prise y est soudée à la pièce qui la tient (liaison détachable de Gazebo, à sa pose du
moment) si la prise mesurée est valide, et lâchée à l'ouverture ; DART ne sait pas tenir une
pierre par frottement dans un quart de tour ni un roulis. balayage rejoue une séquence avec la
pile décalée (erreur d'odométrie à l'arrivée), out/balayage_<scénario>.md résume ; prise_mur
juge la prise du mur seule, sans liaison détachable (voir initial).

Hypothèses : pierre de 0,1 kg (comme stone.sdf), frottement carton/table 0,5, EVA/carton 0,8.
Variables : BENCH_MODEL (model par défaut, model_butees pour la proposition de butées de
export_bench.py --butees), BENCH_OUT (dossier des résultats, out par défaut), BENCH_GUI (ouvre
la fenêtre Gazebo, joue la séquence 20 s après, attend qu'on la ferme), BENCH_OFFSET (décalage
de la pile « dx,dy,dlacet » en mm, mm et degrés : x vers l'avant du robot, y à sa gauche),
BENCH_RTF (facteur temps réel, 1 par défaut), BENCH_SWEEP (sous-ensemble des décalages,
« dx,dy,dlacet;… »), BENCH_PAGE_STRICTE (séquences de la page sans les corrections du banc).
"""

from __future__ import annotations

import json
import math
import os
import subprocess
import sys
import threading
import traceback
import time

import numpy as np
import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import JointState
from std_msgs.msg import Empty, Float64, String
from tf2_msgs.msg import TFMessage

from kinematics import Chain, quat

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, os.environ.get('BENCH_OUT', 'out'))
GUI = bool(os.environ.get('BENCH_GUI'))            # fenêtre Gazebo (affichage transmis au conteneur)
GUI_DELAY = 20.0                                   # temps laissé à la fenêtre pour s'ouvrir (s)
MODEL = os.environ.get('BENCH_MODEL', 'model')     # model, ou model_butees (export_bench --butees)
RTF = float(os.environ.get('BENCH_RTF', '1'))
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


def stone_sdf(name: str, x: float, y: float, yaw: float, level: int) -> str:
    sx, sy, sz = STONE
    m = STONE_MASS
    z = (level + 1) * (sz - OVERLAP) - sz / 2
    return f"""
    <model name="{name}">
      <pose>{x} {y} {z} 0 0 {yaw}</pose>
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


def weld_topic(parent: str, stone: str) -> str:
    return f'/bench/weld/{parent}/{stone}'


def weld_sdf(parent: str, stone: str) -> str:
    t = weld_topic(parent, stone)
    return f"""
      <plugin filename="gz-sim-detachable-joint-system" name="gz::sim::systems::DetachableJoint">
        <parent_link>{parent}</parent_link><child_model>{stone}</child_model><child_link>link</child_link>
        <attach_topic>{t}/attach</attach_topic><detach_topic>{t}/detach</detach_topic>
        <output_topic>{t}/state</output_topic>
      </plugin>"""


def world_sdf(offset=(0.0, 0.0, 0.0), welds=()) -> str:
    """Monde du banc : pile décalée de offset (dx m, dy m, dlacet rad) par rapport à la pose que
    le robot croit (PILE_FRONT) ; welds = corps du robot auxquels une pierre peut être soudée."""
    dx, dy, dyaw = offset
    x = PILE_FRONT + STONE[0] / 2 + dx
    stones = ''.join(stone_sdf(f'S{k + 1}', x, dy, dyaw, k) for k in range(3))
    plugins = ''.join(weld_sdf(p, s) for p in welds for s in ('S1', 'S2', 'S3'))
    return f"""<?xml version="1.0"?>
<sdf version="1.10">
  <world name="bench">
    <physics name="1ms" type="ignored"><max_step_size>0.001</max_step_size>
      <real_time_factor>{RTF}</real_time_factor><real_time_update_rate>{1000 * RTF:.0f}</real_time_update_rate></physics>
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
    <include><uri>model://{MODEL}</uri><name>galileo_prehenseur</name>{plugins}
    </include>{stones}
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


def mat(p) -> np.ndarray:
    """Matrice 4 × 4 d'une pose (x, y, z, qx, qy, qz, qw)."""
    t = np.eye(4)
    t[:3, :3] = quat(p[3:])
    t[:3, 3] = p[:3]
    return t


# points d'une pierre (coins, milieux d'arêtes, centres de faces) dans son repère
STONE_PTS = np.array([(a * STONE[0] / 2, b * STONE[1] / 2, c * STONE[2] / 2, 1.0)
                      for a in (-1, 0, 1) for b in (-1, 0, 1) for c in (-1, 0, 1)])
# bloc du châssis dans le repère base (export_bench.COLLISIONS['base'] : x avant, y gauche, z haut)
CHASSIS = ((-0.113, 0.1107), (-0.165, 0.165), (0.010, 0.330))


class Bench(Node):
    def __init__(self, welds=()) -> None:
        super().__init__('prehenseur_bench', parameter_overrides=[
            Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        self.pub = {j: self.create_publisher(Float64, f'/bench/{j}', 10) for j in JOINTS}
        self.welds = list(welds)
        self.weld_pub = {}
        self.weld_state: dict[tuple, str] = {}
        self.held: dict[str, tuple] = {}      # pierre soudée -> (corps, pose relative 4 × 4)
        self.watch = {}                       # pierre -> bas mini, haut maxi, intrusion dans le châssis
        self.metrics: dict[str, object] = {}
        for parent in self.welds:
            for st in ('S1', 'S2', 'S3'):
                t = weld_topic(parent, st)
                self.weld_pub[parent, st] = (self.create_publisher(Empty, f'{t}/attach', 10),
                                             self.create_publisher(Empty, f'{t}/detach', 10))
                self.create_subscription(String, f'{t}/state',
                                         lambda m, k=(parent, st): self.weld_state.__setitem__(k, m.data), 10)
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
        self.timeline: list[dict] = []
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
        self._watch_held()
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

    def _watch_held(self) -> None:
        """Pierres soudées : DART ne les fait plus toucher le robot, on mesure donc à part leur
        point le plus bas (table), le plus haut (350 mm) et leur entrée dans le bloc du châssis."""
        with self.lock:
            held = dict(self.held)
            poses = {k: self.poses.get(k) for k in held}
            q = dict(self.q)
        if not held or not q:
            return
        base = np.linalg.inv(CHAIN.poses(q)['base'])
        for st, p in poses.items():
            if p is None:
                continue
            w = (mat(p) @ STONE_PTS.T).T
            loc = (base @ w.T).T
            depth = 0.0
            for v in loc:
                d = min(min(v[i] - CHASSIS[i][0], CHASSIS[i][1] - v[i]) for i in range(3))
                depth = max(depth, d)
            lo, hi, dp = self.watch.get(st, (1.0, 0.0, 0.0))
            self.watch[st] = (min(lo, w[:, 2].min()), max(hi, w[:, 2].max()), max(dp, depth))

    def metric(self, name: str, value) -> None:
        self.metrics[name] = value
        self.get_logger().info(f'  mesure {name} : {value}')

    # ------------------------------------------------------------------ soudure
    def _weld_wait(self, key, state: str, dt: float = 1.0) -> bool:
        end = self.sim + dt
        while self.sim < end:
            if self.weld_state.get(key) == state:
                return True
            time.sleep(0.005)
        return False

    def release_all(self) -> None:
        """La liaison détachable soude l'enfant au démarrage : tout lâcher avant la séquence."""
        for key, (_, det) in self.weld_pub.items():
            for _ in range(3):
                det.publish(Empty())
                if self._weld_wait(key, 'detached'):
                    break
            else:
                raise RuntimeError(f'liaison {key} jamais lâchée : {self.weld_state.get(key)}')

    def freeze(self, *joints: str) -> None:
        """Consigne = mesure : une pierre soudée ne touche plus le robot, une pièce qui la pressait
        la traverserait ; elle reste là où la prise l'a arrêtée."""
        with self.lock:
            for j in joints:
                self.cmd[j] = self.q[j]

    def weld(self, parent: str, stones) -> None:
        for st in stones:
            with self.lock:
                rel = np.linalg.inv(CHAIN.poses(dict(self.q))[parent]) @ mat(self.poses[st])
            att, _ = self.weld_pub[parent, st]
            for _ in range(3):
                att.publish(Empty())
                if self._weld_wait((parent, st), 'attached'):
                    break
            else:
                raise RuntimeError(f'{st} jamais soudée à {parent}')
            with self.lock:
                self.held[st] = (parent, rel)

    def unweld(self, stones) -> None:
        for st in stones:
            parent, _ = self.held[st]
            _, det = self.weld_pub[parent, st]
            for _ in range(3):
                det.publish(Empty())
                if self._weld_wait((parent, st), 'detached'):
                    break
            else:
                raise RuntimeError(f'{st} jamais lâchée par {parent}')
            with self.lock:
                del self.held[st]

    # ------------------------------------------------------------------ séquence
    PRIMITIVES = {'wait', 'move', 'follow', 'forward', 'par', 'drive', 'turn', 'go', 'rev', 'back',
                  'head', 'roll_to', '_log'}

    def _log(self, kind: str, dt: float, joints) -> None:
        """Chronologie : chaque geste avec sa durée, ses articulations et la ligne de la séquence
        qui l'a demandé (le premier appelant qui n'est pas une primitive)."""
        where = next((f'{f.name}:{f.lineno}' for f in reversed(traceback.extract_stack())
                      if f.name not in self.PRIMITIVES), '?')
        self.timeline.append({'t': round(self.sim, 3), 'dt': round(dt, 3), 'geste': kind,
                              'articulations': sorted(joints), 'ligne': where})

    def wait(self, dt: float) -> None:
        self._log('attente', dt, ())
        end = self.sim + dt
        while self.sim < end:
            time.sleep(0.002)

    def move(self, dt: float, **targets: float) -> None:
        """Consignes vers targets en dt secondes simulées, profil en cosinus : vitesse nulle aux
        deux bouts, accélération bornée (pi² d / 2 dt²), comme la rampe de la carte moteurs."""
        start = {j: self.cmd[j] for j in targets}
        self.follow(dt, lambda g: {j: start[j] + (v - start[j]) * g for j, v in targets.items()})

    def follow(self, dt: float, fn) -> None:
        """Consignes fn(g) pendant dt secondes simulées, g de 0 à 1 en cosinus."""
        self._log('mouvement', dt, fn(1.0))
        t0 = self.sim
        while True:
            f = min(1.0, (self.sim - t0) / dt) if dt > 0 else 1.0
            g = 0.5 - 0.5 * math.cos(math.pi * f)
            tg = fn(g)
            with self.lock:
                self.cmd.update(tg)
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


def initial(b: Bench, lift: bool = True) -> None:
    """Position de départ, vérifiée. lift=False : la séquence monte aussitôt la tête, l'ascenseur
    n'est pas jugé ici. Avec des liaisons détachables dans le monde (soudure automatique au
    démarrage), la tête ne tient plus L 200 : elle redescend en butée basse à pleine vitesse,
    alors qu'elle suit une consigne haute (0,13 m). Artefact de DART, absent sans liaison
    (prise_mur, mur) ; un scénario qui a besoin de L 200 s'arrête donc ici."""
    b.move(0.01, left_carriage=-0.001, right_carriage=-0.001, bridge=math.radians(90))
    b.wait(1.5)
    joints = ['head_roll', 'bridge', 'finger', 'left_carriage', 'right_carriage'] + (['head_lift'] if lift else [])
    off = {j: round(b.q[j] - b.cmd[j], 4) for j in joints if abs(b.q[j] - b.cmd[j]) > 0.003}
    b.check('articulations à leur consigne au départ', not off, off)
    if off:
        raise RuntimeError(f'articulations hors consigne au départ : {off}')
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


def grab(b: Bench, lift: float = 0.0) -> None:
    """Prise d'une pile entière : tenailles sorties, pile en butée sur la tête, serrage. lift :
    tête montée de lift (m) pendant l'approche."""
    initial(b)
    # pont relevé et doigt fermé, le doigt dépasse de 25 mm devant la face de prise (à 320–335 mm
    # du sol) et pousse S3 hors de la pile avant que la tête ne touche : doigt ouvert pour le mur
    b.move(1.2, left_carriage=0.098, right_carriage=0.098, finger=math.radians(100), head_lift=lift)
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


# ---------------------------------------------------------------------------------------------
# Séquences de la page 3D (mechanical/prehenseur_mecanique/index.html, wallSeq et doorSeq).
# La page place la pile à (−350, −800) mm et part de (−350, −450) cap −90° ; ici la pile est en
# (PILE_C, 0) et le robot part de l'origine cap 0 : page -> banc par la pile, tourné de +90°.
PAGE_PILE = (-350.0, -800.0)
PILE_C = PILE_FRONT + STONE[0] / 2
SOUTH = -math.pi / 2
XD, SX, YS = -175.0, -335.0, -175.0                 # doorSeq : zone de mur, cour
H = STONE[2] * 1000 - OVERLAP * 1000                # pas de la pile (mm)
# La page approche la tête 2 mm au-dessus de la pierre (pont à plat) ; le banc du 10 déc. a
# montré que le doigt ouvert descend sous le plan de contact et accroche la pierre : la tête
# arrive 12 mm au-dessus puis descend une fois au contact (seul écart à la page, avec la pile
# qui n'est plus levée de 4 mm : la tenaille retenue la fait glisser).
HIGH = 12.0
# Écart à la page (mur) : pont relevé, le doigt ouvert dépasse encore de 6 à 8 mm la face de prise
# et passe 1 mm au-dessus de S3 (330 mm) ; il en accroche l'arête et la pousse de 8 mm. Tête
# montée de 5 mm à l'approche : le patin reste sur S2 (193–211 mm), le doigt passe à 6 mm.
WALL_LIFT = 0.005
PILLAR_CLEAR = os.environ.get('BENCH_PAGE_STRICTE') is None     # BENCH_PAGE_STRICTE : recul de la page
SPEED = {'drive_x': None, 'drive_y': None, 'drive_yaw': (2.5, 0.4, 6.0), 'head_lift': (0.120, 0.2, 0.15),
         'head_roll': (math.radians(200), 0.25, 4.0), 'bridge': (4.0, 0.25, 6.0), 'finger': (5.0, 0.2, 6.0),
         'left_carriage': (0.150, 0.15, 0.2), 'right_carriage': (0.150, 0.15, 0.2)}


def top(k: int) -> float:
    """Dessus de la k-ième pierre d'une pile (mm)."""
    return k * H


def lz(mm: float) -> float:
    """Consigne d'ascenseur pour une hauteur L de la page (mm)."""
    return mm / 1000 - L_REF


class Page:
    """Les primitives de la classe Seq de la page, en coordonnées de la page (mm, rad)."""

    def __init__(self, b: Bench) -> None:
        self.b = b

    @staticmethod
    def xy(px: float, py: float) -> tuple[float, float]:
        return PILE_C - (py - PAGE_PILE[1]) / 1000, (px - PAGE_PILE[0]) / 1000

    def dur(self, tg: dict) -> float:
        """Durée de la page (vitesse + temps mort par axe, la plus longue), allongée si le profil
        en cosinus dépasserait la vitesse de l'articulation dans le modèle."""
        c, d = self.b.cmd, 0.0
        dd = math.hypot(tg.get('drive_x', c['drive_x']) - c['drive_x'], tg.get('drive_y', c['drive_y']) - c['drive_y'])
        if dd > 0.0005:
            d = max(d, dd / 0.350 + 0.5, math.pi / 2 * dd / 0.9)
        for j, v in tg.items():
            r = SPEED.get(j)
            delta = abs(v - c[j])
            if r and delta > 1e-6:
                d = max(d, delta / r[0] + r[1], math.pi / 2 * delta / (0.9 * r[2]))
        return d

    def par(self, **tg: float) -> None:
        d = self.dur(tg)
        if d:
            self.b.move(d, **tg)

    def drive(self, px: float, py: float, **extra: float) -> None:
        x, y = self.xy(px, py)
        self.par(drive_x=x, drive_y=y, **extra)

    def turn(self, a: float, **extra: float) -> None:
        cur = self.b.cmd['drive_yaw']
        d = math.atan2(math.sin(a + math.pi / 2 - cur), math.cos(a + math.pi / 2 - cur))
        self.par(drive_yaw=cur + d, **extra)

    def heading(self, px: float, py: float) -> float:
        """Cap de la page vers un point."""
        x, y = self.xy(px, py)
        return math.atan2(y - self.b.cmd['drive_y'], x - self.b.cmd['drive_x']) - math.pi / 2

    def go(self, px: float, py: float, a: float) -> None:
        self.turn(self.heading(px, py))
        self.drive(px, py)
        self.turn(a)

    def rev(self, px: float, py: float) -> None:
        self.turn(self.heading(px, py) + math.pi)
        self.drive(px, py)

    def back(self, mm: float) -> None:
        """Recul en ligne droite suivant le cap courant."""
        c = self.b.cmd
        self.par(drive_x=c['drive_x'] - mm / 1000 * math.cos(c['drive_yaw']),
                 drive_y=c['drive_y'] - mm / 1000 * math.sin(c['drive_yaw']))

    def head(self, mm: float) -> None:
        self.par(head_lift=lz(mm))

    def roll_to(self, deg: float, mm: float, stone: str, **extra: float) -> None:
        """rollTo de la page : roulis et ascenseur ensemble, la hauteur bornée pour que la pierre
        tenue reste entre 4 et 348 mm du sol (extension calculée depuis sa pose soudée). extra :
        consignes d'autres articulations menées dans le même temps (le plus long des deux)."""
        b = self.b
        start = {j: b.cmd[j] for j in extra}
        parent, rel = b.held[stone]
        r1 = max(-math.pi + 0.002, min(math.pi - 0.002, math.radians(deg)))
        r0, l0, l1 = b.cmd['head_roll'], b.cmd['head_lift'], lz(mm)
        with b.lock:
            q = dict(b.q)
        table = []
        for i in range(61):
            r = r0 + (r1 - r0) * i / 60
            t = CHAIN.poses(dict(q, head_roll=r, head_lift=0.0))[parent] @ rel
            z = (t @ STONE_PTS.T)[2]
            table.append((z.min(), z.max()))

        def fn(g: float) -> dict:
            k = g * 60
            i = min(59, int(k))
            f = k - i
            lo = table[i][0] + (table[i + 1][0] - table[i][0]) * f
            hi = table[i][1] + (table[i + 1][1] - table[i][1]) * f
            lift = l0 + (l1 - l0) * g
            tg = {j: start[j] + (v - start[j]) * g for j, v in extra.items()}
            tg.update(head_roll=r0 + (r1 - r0) * g, head_lift=min(0.348 - hi, max(0.004 - lo, lift)))
            return tg
        span = max(abs(l0 - l1), max(abs(a[0] - table[0][0]) for a in table))
        b.follow(max(abs(r1 - r0) / math.radians(200) + 0.25, math.pi / 2 * span / 0.135, self.dur(extra)), fn)


def head_grip(b: Bench, stone: str) -> None:
    """Prise par la tête jugée sur la mesure, puis soudure : doigt calé sur la pierre (pas à sa
    butée de −0,1 rad), pont posé dessus, pierre contre le patin, pas de travers."""
    b.wait(0.4)
    with b.lock:
        q = dict(b.q)
        p = b.poses[stone]
    t = mat(p)
    base = CHAIN.poses(q)['base']
    loc = np.linalg.inv(base) @ t
    bridge_z = q['head_lift'] + L_REF + 0.008
    gap = loc[0, 3] - STONE[0] / 2 - GRIP_FACE
    dz = t[2, 3] + STONE[2] / 2 - bridge_z
    skew = angle_between(np.eye(3).tolist(), loc[:3, :3].tolist())
    v = {'doigt_deg': round(math.degrees(q['finger']), 2), 'patin_mm': round(gap * 1000, 1),
         'pont_mm': round(dz * 1000, 1), 'travers_deg': round(skew, 2),
         'decalage_lateral_mm': round(loc[1, 3] * 1000, 1)}
    ok = q['finger'] > -0.08 and abs(gap) < 0.003 and abs(dz) < 0.003 and skew < 3
    b.check(f'prise de {stone} par la tête (doigt calé, contre le patin < 3 mm, pont posé < 3 mm, travers < 3°)', ok, v)
    if not ok:
        raise RuntimeError(f'prise de {stone} non valide')
    b.freeze('finger', 'head_lift')
    b.weld('head_roll', [stone])


def head_release(b: Bench, stone: str) -> None:
    b.unweld([stone])
    b.wait(0.2)


def upright(p) -> tuple[float, float]:
    """Pierre dressée : écart du grand axe à la verticale (°), hauteur du centre (m)."""
    r = rot(p[3:])
    return math.degrees(math.acos(min(1.0, abs(r[2][1])))), p[2]


def page_door(b: Bench, fast: bool = False) -> None:
    """Porte en un voyage de la page : pile prise (tenaille sur S1-S2, tête sur S3), S1 et S2
    posées dans la cour, S3 et S2 dressées en piliers, S1 retournée en linteau.

    fast (porte_rapide) : mêmes gestes, mêmes vitesses, mais menés ensemble quand ils ne se
    gênent pas ; jamais une rotation et une translation de la base à la fois (différentiel)."""
    pg = Page(b)
    initial(b, lift=False)
    # en match, ce geste se fait pendant le trajet vers la carrière ; pas pendant l'approche : la
    # tête monte moins vite que le robot n'avance et arriverait sous le haut de la pile
    pg.par(left_carriage=0.098, right_carriage=0.098, bridge=0.0, finger=math.radians(100),
           head_lift=lz(top(3) - 8 + HIGH))
    b.start = {k: b.stone(k) for k in ('S1', 'S2', 'S3')}
    approach(b, push=0.0005)
    b.wait(0.3)
    pg.par(left_carriage=0.118, right_carriage=0.118)
    if fast:
        # la tête descend sur S3 pendant que la tenaille serre S1-S2, le doigt se ferme pendant
        # que les servos de la tenaille finissent de caler
        b.move(0.4, left_clamp=clamp(22), right_clamp=clamp(22), head_lift=lz(top(3) - 8))
        pg.par(finger=-0.1)
    else:
        close(b)
    angles = [phi(b.q['left_clamp']), phi(b.q['right_clamp'])]
    b.check('tenaille calée sur la pile avant 22°', all(10 < a < 21.5 for a in angles), [round(a, 2) for a in angles])
    if not fast:
        pg.head(top(3) - 8)
        pg.par(finger=-0.1)
    head_grip(b, 'S3')
    # soudée là où DART la laisse (0,5 mm dans S2), S3 appuierait la pile sur la table de toute la
    # raideur de la soudure : 1 mm plus haut, elle ne pèse plus sur S2, comme le pont qui repose
    pg.head(top(3) - 7)
    tenaille_grip(b, ('S1', 'S2'))
    b.snap('pile prise : tenaille sur S1-S2, tête sur S3')
    pg.rev(SX, YS)
    pg.turn(SOUTH)
    b.unweld(['S1', 'S2'])
    if fast:
        b.move(0.4, left_clamp=0.0, right_clamp=0.0, head_lift=lz(top(3) - 5))
        b.wait(0.4)
        b.snap('dans la cour, tenaille ouverte')
    else:
        b.move(0.4, left_clamp=0.0, right_clamp=0.0)
        b.wait(0.4)
        b.snap('dans la cour, tenaille ouverte')
        pg.head(top(3) - 5)
    pg.drive(SX, 33, left_carriage=-0.001, right_carriage=-0.001)
    s1, s2 = b.stone('S1'), b.stone('S2')
    b.check('S1 et S2 posées l\'une sur l\'autre dans la cour (écart < 5 mm)',
            math.dist(s1[:2], s2[:2]) < 0.005 and abs(s2[2] - s1[2] - STONE[2]) < 0.003,
            [round(math.dist(s1[:2], s2[:2]) * 1000, 1), round((s2[2] - s1[2]) * 1000, 1)])
    for stone, y, roll, k in (('S3', 33.0, 90, 2), ('S2', -33.0, -90, 1)):
        if fast:
            # la pierre se dresse pendant que le robot pivote sur place, et se pose en arrivant
            pg.roll_to(roll, 168, stone, drive_yaw=math.pi / 2)
            pg.drive(XD, y, head_lift=lz(160))
        else:
            pg.roll_to(roll, 168, stone)
            pg.turn(0.0)
            pg.drive(XD, y)
            pg.head(160)
        head_release(b, stone)
        pg.par(finger=math.radians(100))
        b.snap(f'pilier {stone} posé')
        placed = b.stone(stone)
        ang, z = upright(placed)
        b.check(f'pilier {stone} debout (grand axe < 3° de la verticale, centre à 160 ± 6 mm)',
                ang < 3 and abs(z - 0.160) < 0.006, [round(ang, 2), round(z * 1000, 1)])
        if PILLAR_CLEAR:
            # Écart à la page : ouvert, le doigt reste 8 mm sous le plan de contact (JOURNAL), et
            # sur un pilier ce plan est vertical ; reculer tout droit, il accroche la face arrière
            # et traîne le pilier (77 mm au banc). Reculer de 6 mm (11 mm de jeu derrière la face),
            # pivoter de 3° pour l'écarter du pilier, puis reculer.
            pg.back(6.0)
            pg.par(drive_yaw=b.cmd['drive_yaw'] - math.copysign(math.radians(3), roll))
        pg.drive(SX, y)
        moved = math.dist(placed[:2], b.stone(stone)[:2])
        b.check(f"pilier {stone} laissé en place quand le robot s'en va (< 3 mm)", moved < 0.003, round(moved * 1000, 1))
        pg.par(drive_yaw=SOUTH + math.pi / 2, head_roll=0.0, head_lift=lz(top(k) - 8 + HIGH))
        pg.drive(SX, YS)
        pg.head(top(k) - 8)
        pg.par(finger=-0.1)
        nxt = 'S2' if stone == 'S3' else 'S1'
        head_grip(b, nxt)
        pg.head(top(k) - 5)
        if nxt == 'S2':
            pg.drive(SX, -33.0)
    if fast:
        # S1 se retourne pendant que le robot va se placer face à la porte
        x, y = pg.xy(SX, 0.0)
        pg.roll_to(180, 356 - 110, 'S1', drive_x=x, drive_y=y)
    else:
        pg.drive(SX, 0.0)
        pg.roll_to(180, 356 - 110, 'S1')
    if PILLAR_CLEAR:
        # Écart à la page : pivoter en montant balaie le pilier A avec le linteau encore sous 320 mm
        # (pile prise à 2° de travers) ; monter d'abord, puis pivoter
        pg.head(332)
    pg.par(drive_yaw=math.pi / 2, head_lift=lz(332))
    pg.drive(XD - 5, 0)
    pg.head(328)
    head_release(b, 'S1')
    if fast:
        # la tête descend sous le linteau pendant que le doigt s'ouvre
        pg.par(finger=math.radians(100), head_lift=lz(316))
    else:
        pg.par(finger=math.radians(100))
        pg.head(316)
    pg.drive(XD - 200, 0)
    done = b.sim
    b.wait(1.0)
    b.snap('porte posée, robot reculé')
    a, bb, li = b.stone('S3'), b.stone('S2'), b.stone('S1')
    for st, p in (('S3', a), ('S2', bb)):
        ang, z = upright(p)
        b.check(f'pilier {st} toujours debout sous le linteau', ang < 3 and abs(z - 0.160) < 0.006,
                [round(ang, 2), round(z * 1000, 1)])
    axis = np.array(bb[:2]) - np.array(a[:2])
    span = float(np.linalg.norm(axis))
    u = axis / span
    gap = span - STONE[0]
    b.check('écart entre les piliers (cible 50 mm, 40 à 60)', 0.040 < gap < 0.060, round(gap * 1000, 1))
    mid = (np.array(a[:2]) + np.array(bb[:2])) / 2
    d = np.array(li[:2]) - mid
    along, across = float(d @ u), float(d[0] * -u[1] + d[1] * u[0])
    r = rot(li[3:])
    tilt = math.degrees(math.acos(min(1.0, abs(r[2][2]))))
    b.check('linteau posé à plat sur les deux piliers (centre à 375 ± 6 mm, < 3°, débord > 0 des deux côtés)',
            abs(li[2] - 0.375) < 0.006 and tilt < 3 and abs(along) < (STONE[1] - span - STONE[0]) / 2,
            {'hauteur_mm': round(li[2] * 1000, 1), 'inclinaison_deg': round(tilt, 2),
             'decalage_long_mm': round(along * 1000, 1), 'decalage_profondeur_mm': round(across * 1000, 1)})
    # de la position de départ au robot reculé, sans l'attente qui laisse la porte se poser avant
    # la mesure
    b.metric('duree_s', round(done - b.snaps['départ']['t'], 1))


def tenaille_grip(b: Bench, stones, weld: bool = True) -> None:
    """Prise par la tenaille jugée sur la mesure (biellettes calées avant 22°, pierres d'équerre
    et l'une sur l'autre), puis soudure : DART ne tient pas une pile par frottement sur un long
    recul (S1 glissait de 55 mm sur 450 mm, quand 15,7 N par côté en tiennent 8 fois plus).
    Soudée à la tête, immobile tant que la tenaille tient, et pas au châssis : la pile frotte sur
    la table et le châssis n'a aucun jeu vertical, le contact devient insoluble et DART diverge ;
    l'ascenseur, lui, cède (50 N). Une seule liaison par pierre : la tête la reprend ensuite."""
    with b.lock:
        q = dict(b.q)
        ps = {k: b.poses[k] for k in stones}
    inv = np.linalg.inv(CHAIN.poses(q)['base'])
    loc = {k: inv @ mat(p) for k, p in ps.items()}
    angles = [phi(q['left_clamp']), phi(q['right_clamp'])]
    skew = max(angle_between(np.eye(3).tolist(), m[:3, :3].tolist()) for m in loc.values())
    spread = max(abs(loc[i][k, 3] - loc[j][k, 3]) for i in stones for j in stones for k in (0, 1))
    v = {'biellettes_deg': [round(a, 2) for a in angles], 'travers_deg': round(skew, 2),
         'ecart_entre_pierres_mm': round(spread * 1000, 1),
         'decalage_lateral_mm': [round(m[1, 3] * 1000, 1) for m in loc.values()]}
    ok = all(10 < a < 21.5 for a in angles) and skew < 3 and spread < 0.003
    b.check(f'prise de {"-".join(stones)} par la tenaille (calée avant 22°, travers < 3°, pierres alignées < 3 mm)', ok, v)
    if not ok:
        raise RuntimeError('prise par la tenaille non valide')
    if weld:
        b.freeze('left_clamp', 'right_clamp', 'head_lift', 'head_roll')
        b.weld('head_roll', stones)


def page_wall(b: Bench) -> None:
    """Mur de la page : pile prise par la tenaille, retour en arrière, demi-tour, pose."""
    pg = Page(b)
    grab(b, WALL_LIFT if PILLAR_CLEAR else 0.0)
    tenaille_grip(b, ('S1', 'S2', 'S3'))
    pg.drive(-350, -450)
    pg.go(-325, 0, 0.0)
    pg.drive(-175, 0)
    b.unweld(['S1', 'S2', 'S3'])
    b.move(0.4, left_clamp=0.0, right_clamp=0.0)
    b.wait(0.3)
    pg.drive(-330, 0, left_carriage=-0.001, right_carriage=-0.001)
    b.wait(1.0)
    b.snap('mur posé, robot reculé')
    rep = stack_report(b)
    b.check('mur debout et aligné (écart < 5 mm, lacet < 2°, inclinaison < 2°)',
            rep['ecart_xy_mm'] < 5 and rep['ecart_lacet_deg'] < 2 and rep['inclinaison_max_deg'] < 2, rep)
    x, y = Page.xy(-175, 0)
    aim = (x, y + GRIP_FACE + STONE[0] / 2)                   # pile visée : robot cap 0 de la page, +y du banc
    err = [round((b.stone('S1')[i] - aim[i]) * 1000, 1) for i in range(2)]
    b.metric('ecart_pose_mur_mm', err)
    b.metric('duree_s', round(b.sim - b.snaps['départ']['t'], 1))


def grab_wall(b: Bench) -> None:
    """Prise du mur de la page jugée seule, sans liaison détachable dans le monde : sert au
    balayage des décalages (au démarrage, la soudure automatique de Gazebo colle la tête en butée
    basse, et la prise se juge avant toute soudure)."""
    grab(b, WALL_LIFT if PILLAR_CLEAR else 0.0)
    tenaille_grip(b, ('S1', 'S2', 'S3'), weld=False)


SCENARIOS = {'prise': grip, 'mur': wall, 'porte': door, 'page_mur': page_wall, 'page_porte': page_door,
             'porte_rapide': lambda b: page_door(b, fast=True),
             'prise_mur': grab_wall}
WELDS = {'page_mur': ('head_roll',), 'page_porte': ('head_roll',), 'porte_rapide': ('head_roll',)}


def run(name: str, offset=(0.0, 0.0, 0.0), out: str = OUT, tag: str = '') -> dict:
    """offset : décalage de la pile (dx mm, dy mm, dlacet °)."""
    os.makedirs(out, exist_ok=True)
    tag = tag or name
    welds = WELDS.get(name, ())
    world = os.path.join(out, f'{tag}.sdf')
    with open(world, 'w', encoding='utf-8') as f:
        f.write(world_sdf((offset[0] / 1000, offset[1] / 1000, math.radians(offset[2])), welds))
    env = dict(os.environ, GZ_SIM_RESOURCE_PATH=HERE)
    gz = subprocess.Popen(['gz', 'sim', '-s', '-r', '-v', '2', world], env=env)
    gui = subprocess.Popen(['gz', 'sim', '-g', '-v', '1'], env=env) if GUI else None
    bridges = ['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
               '/world/bench/model/galileo_prehenseur/joint_state@sensor_msgs/msg/JointState[gz.msgs.Model']
    bridges += [f'/model/{s}/pose@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V' for s in ('S1', 'S2', 'S3')]
    bridges += [f'/bench/{j}@std_msgs/msg/Float64]gz.msgs.Double' for j in JOINTS]
    for w in welds:
        for st in ('S1', 'S2', 'S3'):
            t = weld_topic(w, st)
            bridges += [f'{t}/attach@std_msgs/msg/Empty]gz.msgs.Empty', f'{t}/detach@std_msgs/msg/Empty]gz.msgs.Empty',
                        f'{t}/state@std_msgs/msg/String[gz.msgs.StringMsg']
    remap = ['--ros-args', '-r', '/world/bench/model/galileo_prehenseur/joint_state:=/bench/joint_state']
    for s in ('S1', 'S2', 'S3'):
        remap += ['-r', f'/model/{s}/pose:=/bench/pose/{s}']
    bridge = subprocess.Popen(['ros2', 'run', 'ros_gz_bridge', 'parameter_bridge', *bridges, *remap])
    b = Bench(welds)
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
        b.release_all()
        b.wait(0.5)
        SCENARIOS[name](b)
    except Exception as exc:  # noqa: BLE001 - le verdict doit sortir quoi qu'il arrive
        b.check('scénario mené au bout', False, repr(exc))
    finally:
        watch = {k: {'bas_mm': round(v[0] * 1000, 1), 'haut_mm': round(v[1] * 1000, 1),
                     'dans_le_chassis_mm': round(v[2] * 1000, 1)} for k, v in b.watch.items()}
        result = {'scenario': name, 'decalage_pile': {'dx_mm': offset[0], 'dy_mm': offset[1], 'dlacet_deg': offset[2]},
                  'snaps': b.snaps, 'checks': b.checks, 'metrics': b.metrics, 'pierres_tenues': watch,
                  'chronologie': b.timeline}
        with open(os.path.join(out, f'{tag}.json'), 'w', encoding='utf-8') as f:
            json.dump(result, f, ensure_ascii=False, indent=1)
        with open(os.path.join(out, f'{tag}.csv'), 'w', encoding='utf-8') as f:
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


# Décalages de la pile balayés (dx mm vers l'avant du robot, dy mm à sa gauche, dlacet °) : ce que
# l'odométrie peut laisser à l'arrivée sur une carrière.
SWEEP = [(0, 0, 0), (0, 5, 0), (0, -5, 0), (0, 10, 0), (0, -10, 0), (0, 15, 0), (0, -15, 0), (0, 20, 0),
         (0, 0, 2), (0, 0, -2), (0, 0, 5), (0, 0, -5), (-5, 0, 0), (-10, 0, 0), (5, 0, 0), (10, 0, 0),
         (0, 10, 3)]


def sweep(name: str) -> int:
    out = os.path.join(OUT, f'balayage_{name}')
    rows = []
    only = os.environ.get('BENCH_SWEEP')                # « 0,0,2;5,0,0 » : sous-ensemble de SWEEP
    offsets = [tuple(int(v) for v in o.split(',')) for o in only.split(';')] if only else SWEEP
    for off in offsets:
        r = run(name, off, out, f'{name}_{off[0]:+d}_{off[1]:+d}_{off[2]:+d}')
        bad = [c['check'] for c in r['checks'] if not c['ok']]
        rows.append((off, not bad, bad[0] if bad else '', r['metrics']))
    lines = [f"# Balayage {name} : pile décalée à l'arrivée", '',
             '| dx (mm) | dy (mm) | lacet (°) | verdict | premier échec | mesures |', '|---:|---:|---:|---|---|---|']
    for off, ok, first, m in rows:
        lines.append(f'| {off[0]} | {off[1]} | {off[2]} | {"OK" if ok else "échec"} | {first} | '
                     f'{json.dumps(m, ensure_ascii=False)} |')
    with open(os.path.join(OUT, f'balayage_{name}.md'), 'w', encoding='utf-8') as f:
        f.write(chr(10).join(lines) + chr(10))
    print(chr(10).join(lines))
    return sum(not ok for _, ok, _, _ in rows)


def main() -> None:
    rclpy.init()
    if len(sys.argv) > 1 and sys.argv[1] == 'balayage':
        names = sys.argv[2:] or ['page_porte', 'page_mur']
        failed = sum(sweep(n) for n in names)
        rclpy.shutdown()
        print(f'{failed} décalage(s) en échec')
        sys.exit(0)
    # tout : sans page_mur, que l'artefact de démarrage arrête (voir initial)
    names = ([n for n in SCENARIOS if n != 'page_mur'] if len(sys.argv) < 2 or sys.argv[1] == 'tout'
             else [sys.argv[1]])
    offset = tuple(float(v) for v in os.environ.get('BENCH_OFFSET', '0,0,0').split(','))
    failed = 0
    for n in names:
        r = run(n, offset)
        failed += sum(not c['ok'] for c in r['checks'])
    rclpy.shutdown()
    print(f'{failed} contrôle(s) en échec')
    sys.exit(1 if failed else 0)


if __name__ == '__main__':
    main()
