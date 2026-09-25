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

"""Pure operator-screen logic: what the screen shows and allows in each state."""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum, IntEnum
from typing import Dict, Optional, Tuple

from galileo_config.walls import Wall


class Side(IntEnum):
    """Team colour; values are the CalibrateStart side constants."""

    YELLOW = 0
    BLUE = 1


class Placement(IntEnum):
    """Where the sequence starts from; values are CalibrateStart constants."""

    PLACED_AT_CORNER = 1
    KEEP_ESTIMATE = 2


class Level(Enum):
    """Severity of the status banner."""

    OK = 'ok'
    WARN = 'warn'
    ERROR = 'error'


class Phase(Enum):
    """Life of the last start sequence this screen launched."""

    IDLE = 'idle'
    SENDING = 'sending'
    RUNNING = 'running'
    SUCCEEDED = 'succeeded'
    FAILED = 'failed'


# Wire constants of HalStatus, CalibrateStart.Feedback and MotionOutcome. They
# are restated so this module stays importable without ROS; test_constants.py
# pins every value to the generated interfaces so the two cannot drift apart.
HAL_READY = 1
HAL_STATES: Dict[int, Tuple[str, Level]] = {
    0: ('Initialisation', Level.WARN),
    HAL_READY: ('Prêt', Level.OK),
    2: ('En mouvement', Level.OK),
    3: ('Dégradé', Level.WARN),
    4: ('Arrêt d’urgence', Level.ERROR),
    5: ('Défaut', Level.ERROR),
}
STEP_DECLARE, STEP_REACH_STAGING, STEP_DOCK, STEP_REACH_START = 0, 1, 2, 3
OUTCOME_SUCCEEDED = 1
# Operator advice per outcome code, in the words of the start procedure.
OUTCOME_ADVICE: Dict[int, Tuple[str, str]] = {
    2: ('Annulée', 'Relancer quand le robot est prêt.'),
    3: ('Mouvement bloqué',
        'Vérifier que rien ne gêne le robot, puis relancer sans le déplacer.'),
    4: ('Temps dépassé', 'Relancer sur place, sans déplacer le robot.'),
    5: ('Arrêt d’urgence', 'Réarmer l’arrêt, puis relancer sans déplacer le robot.'),
    6: ('Pose périmée',
        'Vérifier le HAL et l’odométrie, reposer le robot près du coin, puis relancer.'),
    9: ('Mur jamais touché',
        'Le robot était bien plus loin que prévu : le reposer près du coin.'),
    10: ('Refusé par le robot',
         'Une autre manœuvre tient le robot, ou il est trop près d’un mur : '
         'attendre, ou le reposer avec plus de marge.'),
    11: ('Autorité perdue', 'Relancer sur place, sans déplacer le robot.'),
    12: ('Communication perdue',
         'Vérifier les nœuds du robot, reposer le robot près du coin, puis relancer.'),
    13: ('Contact non confirmé',
         'Arrêt loin du mur ou de travers : dégager le chemin, reposer le robot '
         'près du coin.'),
    14: ('Pose changée en route', 'Reposer le robot près du coin, puis relancer.'),
    16: ('Recalage incohérent',
         'Un contact contredit la pose (PAMI, pierre, robot posé trop loin) : '
         'dégager le chemin, reposer le robot près du coin.'),
}
# Outcomes after which the published estimate is still what it was before the
# failure: an interrupted motion, not a wrong contact nor a lost pose. Only
# these, and a success, let the operator rerun without placing the robot again.
ESTIMATE_KEPT = frozenset({OUTCOME_SUCCEEDED, 2, 3, 4, 5, 11})
SIDE_NAMES = {Side.YELLOW: 'jaune', Side.BLUE: 'bleu'}
WALL_NAMES = {Wall.NORTH: 'nord', Wall.SOUTH: 'sud', Wall.EAST: 'est', Wall.WEST: 'ouest'}


@dataclass(frozen=True)
class ScanSnapshot:
    """One LiDAR revolution, in the sensor frame, as the robot received it."""

    angle_min: float
    angle_increment: float
    range_min: float
    range_max: float
    ranges: Tuple[float, ...]


@dataclass(frozen=True)
class RobotState:
    """What the public interfaces currently say about the robot."""

    hal_state: Optional[int] = None
    hal_detail: str = ''
    session_id: str = ''
    estop_active: bool = False
    pose: Optional[Tuple[float, float, float]] = None
    bounds: Optional[Tuple[float, float, float]] = None
    pose_valid: bool = False
    calibration_available: bool = False
    # Latest scan, only while fresh: a stale one would show obstacles gone.
    scan: Optional[ScanSnapshot] = None


@dataclass(frozen=True)
class SequenceState:
    """Progress and outcome of the last sequence launched from this screen."""

    phase: Phase = Phase.IDLE
    step: Optional[int] = None
    wall: int = 0
    contact_index: int = 0
    contact_count: int = 0
    outcome_code: Optional[int] = None
    outcome_detail: str = ''
    session_id: str = ''
    # Last word from the operator's own actions (placement, reset).
    notice: str = ''


@dataclass(frozen=True)
class ScreenView:
    """Everything the Qt layer displays; it decides nothing on its own."""

    status: str
    level: Level
    pose: str
    headline: str
    advice: str
    can_choose_side: bool
    can_calibrate: bool
    can_relaunch: bool
    can_cancel: bool
    estop_active: bool
    # Drawn on the table view: what the robot believes, never the truth.
    estimate: Optional[Tuple[float, float, float]] = None
    estimate_bounds: Optional[Tuple[float, float, float]] = None
    estimate_valid: bool = False
    # Placed on the table from the estimate, so only drawn when there is one.
    scan: Optional[ScanSnapshot] = None


def present(robot: RobotState, sequence: SequenceState, side: Side) -> ScreenView:
    """Return what the screen shows and allows for this state."""
    busy = sequence.phase in (Phase.SENDING, Phase.RUNNING)
    ready = (
        robot.hal_state == HAL_READY and not robot.estop_active
        and robot.calibration_available and robot.pose_valid and not busy
    )
    # Keeping the estimate is only offered once a sequence ran in the current
    # HAL session and ended without discrediting the pose. A new session means
    # a restarted backend whose pose nobody has vouched for yet.
    estimate_kept = (
        sequence.phase in (Phase.SUCCEEDED, Phase.FAILED)
        and sequence.outcome_code in ESTIMATE_KEPT
        and bool(sequence.session_id) and sequence.session_id == robot.session_id
    )
    headline, advice = _describe(robot, sequence, side, ready)
    return ScreenView(
        status=_status(robot),
        level=_level(robot),
        pose=_pose(robot),
        headline=headline,
        advice=advice,
        can_choose_side=not busy,
        can_calibrate=ready,
        can_relaunch=ready and estimate_kept,
        can_cancel=sequence.phase is Phase.RUNNING,
        estop_active=robot.estop_active,
        estimate=robot.pose,
        estimate_bounds=robot.bounds,
        estimate_valid=robot.pose_valid,
        scan=robot.scan if robot.pose is not None else None,
    )


def _status(robot: RobotState) -> str:
    if robot.hal_state is None:
        return 'Robot : aucune nouvelle du HAL'
    name, _ = HAL_STATES.get(robot.hal_state, (f'état {robot.hal_state}', Level.WARN))
    status = f'Robot : {name}'
    if robot.hal_state != HAL_READY and robot.hal_detail:
        status += f' — {robot.hal_detail}'
    return status


def _level(robot: RobotState) -> Level:
    if robot.hal_state is None:
        return Level.ERROR
    if robot.estop_active:
        return Level.ERROR
    return HAL_STATES.get(robot.hal_state, ('', Level.WARN))[1]


def _pose(robot: RobotState) -> str:
    if robot.pose is None:
        return 'Pose : inconnue'
    x, y, theta = robot.pose
    text = f'Pose : x {x:.3f} m   y {y:.3f} m   cap {theta:+.3f} rad'
    if robot.bounds is not None:
        text += f'   (± {max(robot.bounds[0], robot.bounds[1]) * 100:.1f} cm)'
    if not robot.pose_valid:
        text += '   PÉRIMÉE'
    return text


def _describe(
    robot: RobotState, sequence: SequenceState, side: Side, ready: bool,
) -> Tuple[str, str]:
    colour = SIDE_NAMES[side]
    if sequence.phase is Phase.SENDING:
        return 'Envoi de la séquence…', ''
    if sequence.phase is Phase.RUNNING:
        return _step(sequence), 'Ne pas toucher le robot.'
    if sequence.phase is Phase.SUCCEEDED:
        return (
            'Robot recalé et garé',
            'Vérifier qu’il est entièrement dans la salle du trône, puis poser le '
            'Graal et les PAMI.',
        )
    if sequence.phase is Phase.FAILED:
        code = sequence.outcome_code
        title, advice = OUTCOME_ADVICE.get(
            code if code is not None else -1,
            ('Échec', 'Reposer le robot près du coin, puis relancer.'),
        )
        label = f'{title} (code {code})' if code is not None else title
        detail = f'\n{sequence.outcome_detail}' if sequence.outcome_detail else ''
        return label, advice + detail
    notice = f'\n{sequence.notice}' if sequence.notice else ''
    if not ready:
        return (
            'En attente du robot',
            'La séquence sera disponible quand le robot est prêt.' + notice,
        )
    return (
        f'Poser le robot près du coin sud {colour}',
        'Face à la table, sans toucher les murs : ~4 cm derrière, ~6 cm sur le '
        'flanc au minimum. Puis « Calibrer depuis le coin ».' + notice,
    )


def _step(sequence: SequenceState) -> str:
    progress = (
        f' ({sequence.contact_index + 1}/{sequence.contact_count})'
        if sequence.contact_count else ''
    )
    try:
        wall = WALL_NAMES[Wall(sequence.wall)]
    except ValueError:
        wall = f'bord {sequence.wall}'
    if sequence.step == STEP_DECLARE:
        return 'Déclaration de la pose de coin'
    if sequence.step == STEP_REACH_STAGING:
        return f'Vers le mur {wall}{progress}'
    if sequence.step == STEP_DOCK:
        return f'Accostage du mur {wall}{progress}'
    if sequence.step == STEP_REACH_START:
        return 'Vers la pose de départ'
    return 'Séquence en cours'
