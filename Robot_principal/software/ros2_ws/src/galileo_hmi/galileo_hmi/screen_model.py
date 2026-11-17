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
from typing import Any, Dict, Optional, Tuple

from galileo_config.walls import Wall


class Side(IntEnum):
    """Team colour; values are the CalibrateStart side constants."""

    YELLOW = 0
    BLUE = 1


class Placement(IntEnum):
    """Where the sequence starts from; values are CalibrateStart constants."""

    PLACED_AT_CORNER = 1
    KEEP_ESTIMATE = 2


class MatchPhase(IntEnum):
    """Match cycle as galileo_match publishes it; values are MatchState constants."""

    UNKNOWN = 0
    PREPARING = 1
    ARMED = 2
    RUNNING = 3
    FINISHED = 4


class MatchAction(Enum):
    """What the contextual match button does."""

    NONE = 'none'
    ARM = 'arm'
    # Simulation only: the operator's hand on the start cord.
    PULL_CORD = 'pull_cord'
    NEW_MATCH = 'new_match'


class Level(Enum):
    """Severity of the status banner."""

    OK = 'ok'
    WARN = 'warn'
    ERROR = 'error'


class StepState(Enum):
    """How far a preparation step is, as its badge in the side rail shows it."""

    TODO = 'todo'
    DONE = 'done'
    WARN = 'warn'


@dataclass(frozen=True)
class StepView:
    """One preparation step in the side rail: its state and a word on it."""

    summary: str
    state: StepState = StepState.TODO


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
    2: ('Annulée', '« Relancer ici » quand le robot est prêt.'),
    3: ('Mouvement bloqué',
        'Vérifier que rien ne gêne le robot, puis « Relancer ici » sans le déplacer.'),
    4: ('Temps dépassé', '« Relancer ici », sans déplacer le robot.'),
    5: ('Arrêt d’urgence', 'Réarmer l’arrêt, puis « Relancer ici » sans déplacer le robot.'),
    6: ('Pose périmée',
        'Vérifier le HAL et l’odométrie, reposer le robot près du coin, puis '
        '« Lancer le recalage ».'),
    9: ('Mur jamais touché',
        'Le robot était bien plus loin que prévu : le reposer près du coin.'),
    10: ('Refusé par le robot',
         'Une autre manœuvre tient le robot, ou il est trop près d’un mur : '
         'attendre, ou le reposer avec plus de marge.'),
    11: ('Autorité perdue', '« Relancer ici », sans déplacer le robot.'),
    12: ('Communication perdue',
         'Vérifier les nœuds du robot, reposer le robot près du coin, puis '
         '« Lancer le recalage ».'),
    13: ('Contact non confirmé',
         'Arrêt loin du mur ou de travers : dégager le chemin, reposer le robot '
         'près du coin.'),
    14: ('Pose changée en route', 'Reposer le robot près du coin, puis « Lancer le recalage ».'),
    16: ('Recalage incohérent',
         'Un contact contredit la pose (PAMI, pierre, robot posé trop loin) : '
         'dégager le chemin, reposer le robot près du coin.'),
}
# Outcomes after which the published estimate is still what it was before the
# failure: an interrupted motion, not a wrong contact nor a lost pose. Only
# these, and a success, let the operator rerun without placing the robot again.
END_EMERGENCY_STOP = 2
# Name of galileo_match's permit source on the HAL (ADR-029).
MATCH_PERMIT = 'match'
ESTIMATE_KEPT = frozenset({OUTCOME_SUCCEEDED, 2, 3, 4, 5, 11})
SIDE_NAMES = {Side.YELLOW: 'jaune', Side.BLUE: 'bleu'}
# RunSequence.Result and MoveActuator.Result codes, in the operator's words,
# with whether they count as done; test_constants.py pins them too.
RUN_SUCCEEDED = 1
RUN_RESULTS: Dict[int, str] = {
    RUN_SUCCEEDED: 'terminée', 2: 'échouée', 3: 'refusée', 4: 'arrêtée', 5: 'interrompue',
}
MOVE_REACHED, MOVE_COMMANDED = 1, 2
MOVE_RESULTS: Dict[int, str] = {
    MOVE_REACHED: 'atteint, mesuré', MOVE_COMMANDED: 'commandé, non mesuré',
    3: 'refusé', 4: 'bloqué', 5: 'interrompu', 6: 'remplacé', 7: 'annulé',
}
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
class ActuatorReading:
    """One actuator as the HAL last published it."""

    name: str
    value: float
    measured: bool
    moving: bool


# A sequence of the chosen theme: its name, then the places it takes.
SequenceInfo = Tuple[str, Tuple[str, ...]]

# A named place of the strategy: (name, (x, y, theta)) in table coordinates.
Place = Tuple[str, Tuple[float, float, float]]


@dataclass(frozen=True)
class MatchInfo:
    """Latest match state, with the time left already computed on ROS time."""

    phase: MatchPhase
    side: Side
    remaining: float
    end_reason: int = 0
    blockers: Tuple[str, ...] = ()


@dataclass(frozen=True)
class RobotState:
    """What the public interfaces currently say about the robot."""

    hal_state: Optional[int] = None
    hal_detail: str = ''
    # Permit sources currently withholding motion (HalStatus.inhibit_causes).
    inhibit_causes: Tuple[str, ...] = ()
    session_id: str = ''
    estop_active: bool = False
    pose: Optional[Tuple[float, float, float]] = None
    bounds: Optional[Tuple[float, float, float]] = None
    pose_valid: bool = False
    # What the HAL says the robot occupies, a held stack included (ADR-047);
    # None until it speaks, then robot.yaml's chassis is drawn.
    footprint: Optional[Tuple[Tuple[float, float], ...]] = None
    calibration_available: bool = False
    # Latest scan, only while fresh: a stale one would show obstacles gone.
    scan: Optional[ScanSnapshot] = None
    # None until galileo_match answers: the screen then only prepares.
    match: Optional[MatchInfo] = None
    # The simulation's hand on the start cord answers; never on the robot.
    sim_start_cord: bool = False
    # Themes galileo_strategy offers and the one it will play.
    strategies: Tuple[str, ...] = ()
    strategy: str = ''
    # Geometry of the chosen theme, for the map overlay only.
    yellow_places: Tuple[Place, ...] = ()
    blue_places: Tuple[Place, ...] = ()
    route: Tuple[str, ...] = ()
    # Sequences of the chosen theme, playable alone while preparing.
    sequences: Tuple[SequenceInfo, ...] = ()
    # Actuators as last published, only while fresh.
    actuators: Tuple[ActuatorReading, ...] = ()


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
    # A sequence of the strategy moved the robot since: whatever this start
    # sequence vouched for, the envelope has grown again (ADR-028).
    robot_moved: bool = False


@dataclass(frozen=True)
class ToolState:
    """The last sequence played and actuator moved from the tools pages."""

    run_phase: Phase = Phase.IDLE
    run_name: str = ''
    run_code: Optional[int] = None
    run_detail: str = ''
    move_phase: Phase = Phase.IDLE
    move_actuator: str = ''
    move_code: Optional[int] = None
    move_detail: str = ''
    move_value: float = 0.0
    # The move homes its actuator again first: the lift's re-homing.
    move_home: bool = False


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
    estimate_footprint: Optional[Tuple[Tuple[float, float], ...]] = None
    # Placed on the table from the estimate, so only drawn when there is one.
    scan: Optional[ScanSnapshot] = None
    # Side held by galileo_match, the only authority; None without it.
    side: Optional[Side] = None
    can_reset: bool = True
    match_text: str = 'Match indisponible'
    match_action: MatchAction = MatchAction.NONE
    match_enabled: bool = False
    strategies: Tuple[str, ...] = ()
    strategy: str = ''
    can_choose_strategy: bool = False
    # The chosen theme on the side being played: its places, then the places
    # its tree visits, in order, starting from where the robot starts.
    overlay_places: Tuple[Place, ...] = ()
    overlay_route: Tuple[Place, ...] = ()
    # Armed, running or finished: the screen stays on the match page.
    locked: bool = False
    # What the match page says, and what still prevents arming.
    match_headline: str = ''
    match_advice: str = ''
    blockers: Tuple[str, ...] = ()
    # A successful start sequence in this HAL session still vouches for the pose.
    calibrated: bool = False
    # Last word from the operator's own actions (placement, a refusal).
    notice: str = ''
    # The side rail: one entry per preparation step.
    colour_step: StepView = StepView('')
    strategy_step: StepView = StepView('')
    calibration_step: StepView = StepView('')
    match_step: StepView = StepView('')
    # Tools: sequences of the chosen theme and the places they take.
    sequences: Tuple[SequenceInfo, ...] = ()
    places: Tuple[str, ...] = ()
    can_play_sequence: bool = False
    can_stop_sequence: bool = False
    run_status: str = ''
    run_level: Optional[Level] = None
    # Tools: actuators, and why they cannot move when they cannot.
    actuators: Tuple[ActuatorReading, ...] = ()
    can_move_actuators: bool = False
    actuator_hint: str = ''
    move_status: str = ''
    move_level: Optional[Level] = None
    # Calibration page: the lift homed again on its switch before the sequence.
    can_home_lift: bool = False
    home_status: str = ''
    home_level: Optional[Level] = None


def present(
    robot: RobotState, sequence: SequenceState, side: Side, tools: ToolState = ToolState(),
) -> ScreenView:
    """Return what the screen shows and allows for this state."""
    busy = sequence.phase in (Phase.SENDING, Phase.RUNNING)
    match = robot.match
    # Once armed, nobody touches the robot (rules H.1): read-only but the stop.
    preparing = match is None or match.phase is MatchPhase.PREPARING
    ready = (
        preparing and robot.hal_state == HAL_READY and not robot.estop_active
        and robot.calibration_available and robot.pose_valid and not busy
    )
    same_session = bool(sequence.session_id) and sequence.session_id == robot.session_id
    # Keeping the estimate is only offered once a sequence ran in the current
    # HAL session and ended without discrediting the pose. A new session means
    # a restarted backend whose pose nobody has vouched for yet.
    estimate_kept = (
        sequence.phase in (Phase.SUCCEEDED, Phase.FAILED)
        and sequence.outcome_code in ESTIMATE_KEPT and same_session
    )
    calibrated = (
        sequence.phase is Phase.SUCCEEDED and same_session and robot.pose_valid
        and not sequence.robot_moved
    )
    playing = tools.run_phase in (Phase.SENDING, Phase.RUNNING)
    shown_side = match.side if match is not None else side
    headline, advice = _describe(robot, sequence, side, ready)
    match_headline, match_advice = _describe_match(match)
    match_text, match_action, match_enabled = _match_button(robot, busy)
    return ScreenView(
        status=_status(robot),
        level=_level(robot),
        pose=_pose(robot),
        headline=headline,
        advice=advice,
        can_choose_side=not busy and not playing and preparing,
        can_calibrate=ready and not playing,
        can_relaunch=ready and not playing and estimate_kept,
        can_cancel=sequence.phase is Phase.RUNNING,
        estop_active=robot.estop_active,
        estimate=robot.pose,
        estimate_bounds=robot.bounds,
        estimate_valid=robot.pose_valid,
        estimate_footprint=robot.footprint,
        scan=robot.scan if robot.pose is not None else None,
        side=match.side if match is not None else None,
        can_reset=preparing,
        match_text=match_text,
        match_action=match_action,
        match_enabled=match_enabled,
        strategies=robot.strategies,
        strategy=robot.strategy,
        # Like the side: chosen while preparing, frozen once armed.
        can_choose_strategy=bool(robot.strategies) and preparing and not busy and not playing,
        **_overlay(robot, shown_side),
        locked=not preparing,
        match_headline=match_headline,
        match_advice=match_advice,
        blockers=match.blockers if match is not None and preparing else (),
        calibrated=calibrated,
        notice=sequence.notice,
        colour_step=StepView(SIDE_NAMES[shown_side].capitalize(), StepState.DONE),
        strategy_step=_strategy_step(robot),
        calibration_step=_calibration_step(robot, sequence, busy, calibrated),
        match_step=_match_step(match),
        **_sequence_tools(robot, tools, busy, playing),
        **_actuator_tools(robot, tools, preparing),
        **_home_tools(robot, tools, preparing, busy or playing),
    )


def _sequence_tools(
    robot: RobotState, tools: ToolState, busy: bool, playing: bool,
) -> Dict[str, Any]:
    # galileo_strategy plays a sequence only while the match prepares.
    match = robot.match
    preparing = match is not None and match.phase is MatchPhase.PREPARING
    status, level = '', None
    if tools.run_phase is Phase.SENDING:
        status = f'{tools.run_name} : envoi…'
    elif tools.run_phase is Phase.RUNNING:
        status, level = f'{tools.run_name} en cours. Ne pas toucher le robot.', Level.WARN
    elif tools.run_phase in (Phase.SUCCEEDED, Phase.FAILED):
        word = RUN_RESULTS.get(tools.run_code or -1, 'sans résultat')
        succeeded = tools.run_code == RUN_SUCCEEDED
        # A failure says why; a success needs no more than its word.
        detail = f' : {tools.run_detail}' if tools.run_detail and not succeeded else ''
        status = f'{tools.run_name} {word}{detail}'
        level = Level.OK if succeeded else Level.ERROR
    return {
        'sequences': robot.sequences,
        'places': tuple(name for name, _ in robot.yellow_places),
        'can_play_sequence': preparing and bool(robot.sequences) and not busy and not playing,
        'can_stop_sequence': tools.run_phase is Phase.RUNNING,
        'run_status': status,
        'run_level': level,
    }


def _actuator_tools(robot: RobotState, tools: ToolState, preparing: bool) -> Dict[str, Any]:
    # The HAL refuses a move without its motion permission: say why first.
    if not robot.actuators:
        hint = 'Aucune nouvelle des actionneurs : le HAL ne les publie pas.'
    elif not preparing:
        hint = 'Actionneurs figés : le match est armé ou terminé.'
    elif robot.hal_state is None:
        hint = 'Actionneurs figés : aucune nouvelle du HAL.'
    elif robot.estop_active:
        hint = 'Actionneurs figés : arrêt d’urgence engagé.'
    elif robot.inhibit_causes:
        hint = f'Actionneurs figés : mouvement non permis ({", ".join(robot.inhibit_causes)}).'
    else:
        hint = ''
    status, level = '', None
    if tools.move_phase in (Phase.SENDING, Phase.RUNNING):
        status = f'{tools.move_actuator} : en mouvement…'
    elif tools.move_phase in (Phase.SUCCEEDED, Phase.FAILED):
        word = MOVE_RESULTS.get(tools.move_code or -1, 'sans résultat')
        status = f'{tools.move_actuator} {word} : {tools.move_value:.3f}'
        if tools.move_phase is Phase.FAILED and tools.move_detail:
            status += f' ({tools.move_detail})'
        level = Level.OK if tools.move_phase is Phase.SUCCEEDED else Level.ERROR
    return {
        'actuators': robot.actuators,
        'can_move_actuators': not hint,
        'actuator_hint': hint,
        'move_status': status,
        'move_level': level,
    }


def _home_tools(
    robot: RobotState, tools: ToolState, preparing: bool, busy: bool,
) -> Dict[str, Any]:
    # Like any actuator move, on the HAL's permission, never during a sequence.
    moving = tools.move_phase in (Phase.SENDING, Phase.RUNNING)
    can = not _actuator_tools(robot, tools, preparing)['actuator_hint'] and not busy
    status, level = '', None
    if tools.move_home:
        if moving:
            status = 'Réarmement de l’ascenseur en cours. Ne pas toucher le robot.'
            level = Level.WARN
        elif tools.move_phase is Phase.SUCCEEDED:
            status, level = 'Ascenseur réarmé sur son fin de course.', Level.OK
        elif tools.move_phase is Phase.FAILED:
            word = MOVE_RESULTS.get(tools.move_code or -1, 'sans résultat')
            detail = f' : {tools.move_detail}' if tools.move_detail else ''
            status, level = f'Réarmement de l’ascenseur {word}{detail}', Level.ERROR
    return {'can_home_lift': can and not moving, 'home_status': status, 'home_level': level}


def _strategy_step(robot: RobotState) -> StepView:
    if robot.strategy:
        return StepView(robot.strategy, StepState.DONE)
    if not robot.strategies:
        return StepView('Indisponible', StepState.WARN)
    return StepView('À choisir')


def _calibration_step(
    robot: RobotState, sequence: SequenceState, busy: bool, calibrated: bool,
) -> StepView:
    if busy:
        return StepView('En cours…')
    if sequence.phase is Phase.SUCCEEDED and sequence.robot_moved:
        return StepView('À refaire', StepState.WARN)
    if calibrated:
        if robot.bounds is None:
            return StepView('Fait', StepState.DONE)
        bound = max(robot.bounds[0], robot.bounds[1]) * 100
        return StepView(f'Fait · ± {bound:.1f} cm', StepState.DONE)
    if sequence.phase is Phase.FAILED:
        return StepView('Échec : à refaire', StepState.WARN)
    return StepView('À faire')


def _match_step(match: Optional[MatchInfo]) -> StepView:
    if match is None:
        return StepView('Indisponible', StepState.WARN)
    if match.phase is MatchPhase.PREPARING:
        if not match.blockers:
            return StepView('Prêt à armer')
        count = len(match.blockers)
        return StepView(f'{count} point{"s" if count > 1 else ""} à régler')
    if match.phase is MatchPhase.ARMED:
        return StepView('Armé', StepState.DONE)
    if match.phase is MatchPhase.RUNNING:
        return StepView(f'En cours · {match.remaining:.0f} s', StepState.DONE)
    if match.phase is MatchPhase.FINISHED:
        return StepView('Terminé', StepState.DONE)
    return StepView('État inconnu', StepState.WARN)


def _overlay(robot: RobotState, side: Side) -> Dict[str, Any]:
    places = robot.blue_places if side is Side.BLUE else robot.yellow_places
    where = dict(places)
    visited = [name for name in ('start', *robot.route) if name in where]
    return {
        'overlay_places': places,
        'overlay_route': tuple((name, where[name]) for name in visited),
    }


def _match_button(robot: RobotState, busy: bool) -> Tuple[str, MatchAction, bool]:
    match = robot.match
    if match is None:
        return 'Match indisponible', MatchAction.NONE, False
    if match.phase is MatchPhase.PREPARING:
        return 'Armer', MatchAction.ARM, not match.blockers and not busy
    if match.phase is MatchPhase.ARMED:
        # On the robot a real cord is pulled: the screen never starts a match.
        if robot.sim_start_cord:
            return 'Tirer la tirette (simulation)', MatchAction.PULL_CORD, True
        return 'Armé : tirer la tirette', MatchAction.NONE, False
    if match.phase is MatchPhase.RUNNING:
        return f'Match : {match.remaining:.0f} s', MatchAction.NONE, False
    if match.phase is MatchPhase.FINISHED:
        return 'Nouveau match', MatchAction.NEW_MATCH, True
    return 'Match indisponible', MatchAction.NONE, False


def _describe_match(match: Optional[MatchInfo]) -> Tuple[str, str]:
    if match is None:
        return 'Match indisponible', 'Le nœud match ne répond pas : impossible d’armer.'
    if match.phase is MatchPhase.PREPARING:
        if match.blockers:
            return 'Pas encore prêt', 'À régler avant d’armer :'
        return (
            'Prêt à armer',
            'Une fois armé, plus personne ne touche le robot : le match part à la tirette.',
        )
    if match.phase is MatchPhase.ARMED:
        return 'Armé', 'Ne plus toucher le robot : le match part à la tirette.'
    if match.phase is MatchPhase.RUNNING:
        return f'{match.remaining:.0f} s', 'Match en cours. Ne pas toucher le robot.'
    if match.phase is MatchPhase.FINISHED:
        reason = (
            'arrêt d’urgence' if match.end_reason == END_EMERGENCY_STOP else 'temps écoulé'
        )
        return 'Match terminé', f'Fin : {reason}. « Nouveau match » pour préparer le suivant.'
    return 'État du match inconnu', 'Vérifier le nœud match.'


def _held_by_match(robot: RobotState) -> bool:
    """Armed or finished, the match alone withholds motion: that is expected."""
    return robot.inhibit_causes == (MATCH_PERMIT,) and not robot.estop_active


def _status(robot: RobotState) -> str:
    if robot.hal_state is None:
        return 'Robot : aucune nouvelle du HAL'
    if _held_by_match(robot):
        return 'Robot : immobilisé par le match'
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
    if _held_by_match(robot):
        return Level.OK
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
    if sequence.phase is Phase.SUCCEEDED and sequence.robot_moved:
        return (
            'Le robot a bougé depuis le recalage',
            'Une séquence l’a déplacé : sa marge d’erreur a grandi. « Relancer ici » le '
            'recale là où il est, sans le reposer au coin.',
        )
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
            ('Échec', 'Reposer le robot près du coin, puis « Lancer le recalage ».'),
        )
        label = f'{title} (code {code})' if code is not None else title
        detail = f'\n{sequence.outcome_detail}' if sequence.outcome_detail else ''
        return label, advice + detail
    if not ready:
        return (
            'En attente du robot',
            'Le recalage sera possible dès que le robot est prêt (voir l’état en haut).',
        )
    return (
        f'Poser le robot près du coin nord {colour}',
        'Face à la table, sans toucher les murs : ~4 cm derrière, ~6 cm sur le '
        'flanc au minimum. Puis « Lancer le recalage ».',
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
