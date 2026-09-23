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

"""ROS side of the operator screen: public interfaces only, no display logic."""

from __future__ import annotations

from dataclasses import replace
import threading
import time
from typing import Any, Optional

from action_msgs.msg import GoalStatus
from galileo_hmi.screen_model import (
    OUTCOME_SUCCEEDED,
    Phase,
    Placement,
    RobotState,
    SequenceState,
    Side,
    SIDE_NAMES,
)
from galileo_interfaces.action import CalibrateStart
from galileo_interfaces.msg import HalStatus, LocalizationState
from galileo_interfaces.srv import EmergencyStop, SimPlaceRobot
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool


# How long a reset waits for the canceled sequence to report its end: the
# sequence itself bounds each delegated step, then settles within a few
# seconds.
RESET_TIMEOUT = 10.0


class OperatorNode(Node):
    """Keep the latest public state and forward the operator's requests."""

    def __init__(self) -> None:
        super().__init__('operator_screen')
        self.declare_parameter('fullscreen', False)
        self.declare_parameter('side', 'yellow')
        self._lock = threading.Lock()
        self._robot = RobotState()
        self._sequence = SequenceState()
        self._goal: Any = None
        state_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(HalStatus, 'hal/status', self._on_status, state_qos)
        self.create_subscription(
            LocalizationState, 'localization/state', self._on_localization, state_qos,
        )
        self.create_subscription(Bool, 'emergency_stop/active', self._on_estop, state_qos)
        self._calibrate = ActionClient(self, CalibrateStart, 'localization/calibrate_start')
        self._estop = self.create_client(EmergencyStop, 'emergency_stop')
        # Served only by the simulation (the operator's hands in Gazebo). On
        # the real robot it never answers, and the operator moves the robot.
        self._place = self.create_client(SimPlaceRobot, 'sim/place_robot')

    @property
    def fullscreen(self) -> bool:
        """Return whether the window must cover the whole screen."""
        return bool(self.get_parameter('fullscreen').value)

    @property
    def initial_side(self) -> Side:
        """Return the colour the screen starts on."""
        return Side.BLUE if str(self.get_parameter('side').value) == 'blue' else Side.YELLOW

    def robot_state(self) -> RobotState:
        """Return a coherent snapshot of the robot as last reported."""
        with self._lock:
            robot = self._robot
        return replace(robot, calibration_available=self._calibrate.server_is_ready())

    def sequence_state(self) -> SequenceState:
        """Return a snapshot of the last sequence launched from this screen."""
        with self._lock:
            return self._sequence

    def _on_status(self, message: HalStatus) -> None:
        with self._lock:
            self._robot = replace(
                self._robot,
                hal_state=int(message.state),
                hal_detail=str(message.detail),
                session_id=str(message.session_id),
            )

    def _on_localization(self, message: LocalizationState) -> None:
        with self._lock:
            self._robot = replace(
                self._robot,
                pose=(message.pose.x, message.pose.y, message.pose.theta),
                bounds=(message.error_bound_x, message.error_bound_y,
                        message.error_bound_theta),
                pose_valid=bool(message.valid),
            )

    def _on_estop(self, message: Bool) -> None:
        with self._lock:
            self._robot = replace(self._robot, estop_active=bool(message.data))

    def start_sequence(self, side: Side, placement: Placement) -> None:
        """Send one start sequence; progress arrives through the callbacks."""
        goal = CalibrateStart.Goal()
        goal.side = int(side)
        goal.placement = int(placement)
        with self._lock:
            if self._sequence.phase in (Phase.SENDING, Phase.RUNNING):
                return
            session = self._robot.session_id
            self._sequence = SequenceState(phase=Phase.SENDING, session_id=session)
        future = self._calibrate.send_goal_async(goal, feedback_callback=self._on_feedback)
        future.add_done_callback(self._on_goal_response)

    def select_side(self, side: Side) -> None:
        """Change team: the previous sequence no longer describes the robot."""
        with self._lock:
            if self._sequence.phase in (Phase.SENDING, Phase.RUNNING):
                return
            self._sequence = SequenceState()
        self._place_robot(side)

    def reset(self, side: Side) -> None:
        """Stop the sequence, put the robot back near its corner, clear the screen."""
        self.cancel_sequence()
        threading.Thread(target=self._finish_reset, args=(side,), daemon=True).start()

    def _finish_reset(self, side: Side) -> None:
        deadline = time.monotonic() + RESET_TIMEOUT
        while time.monotonic() < deadline:
            with self._lock:
                busy = self._sequence.phase in (Phase.SENDING, Phase.RUNNING)
            if not busy:
                break
            time.sleep(0.1)
        else:
            self._notify('Réinitialisation : la séquence ne s’est pas arrêtée à temps.')
            return
        with self._lock:
            self._sequence = SequenceState()
        self._place_robot(side)

    def _place_robot(self, side: Side) -> None:
        if not self._place.service_is_ready():
            # Real robot: the operator's hands do this.
            return
        request = SimPlaceRobot.Request()
        request.side = int(side)
        self._place.call_async(request).add_done_callback(
            lambda future: self._on_placed(future, side),
        )

    def _on_placed(self, future: Any, side: Side) -> None:
        response = future.result()
        if response is not None and response.success:
            self._notify(f'Robot reposé près du coin {SIDE_NAMES[side]}.')
        else:
            detail = response.detail if response is not None else 'pas de réponse'
            self._notify(f'Placement refusé : {detail}')

    def _notify(self, notice: str) -> None:
        with self._lock:
            self._sequence = replace(self._sequence, notice=notice)

    def cancel_sequence(self) -> None:
        """Ask the running sequence to stop; the result reports CANCELED."""
        with self._lock:
            goal = self._goal
        if goal is not None:
            goal.cancel_goal_async()

    def set_emergency_stop(self, engage: bool) -> None:
        """Engage or rearm the software stop; the hardware stop stays primary."""
        request = EmergencyStop.Request()
        request.engage = engage
        if self._estop.service_is_ready():
            self._estop.call_async(request)
        else:
            self.get_logger().error('emergency_stop service is unavailable')

    def _on_goal_response(self, future: Any) -> None:
        handle = future.result()
        if handle is None or not handle.accepted:
            self._finish(None, 'la séquence a été refusée par le robot')
            return
        with self._lock:
            self._goal = handle
            self._sequence = replace(self._sequence, phase=Phase.RUNNING)
        handle.get_result_async().add_done_callback(self._on_result)

    def _on_feedback(self, message: Any) -> None:
        feedback = message.feedback
        with self._lock:
            if self._sequence.phase is not Phase.RUNNING:
                return
            self._sequence = replace(
                self._sequence,
                step=int(feedback.step),
                wall=int(feedback.wall),
                contact_index=int(feedback.contact_index),
                contact_count=int(feedback.contact_count),
            )

    def _on_result(self, future: Any) -> None:
        response = future.result()
        if response is None:
            self._finish(None, 'résultat perdu')
            return
        code = int(response.result.outcome.code)
        detail = str(response.result.outcome.detail)
        if code == OUTCOME_SUCCEEDED and response.status != GoalStatus.STATUS_SUCCEEDED:
            # Two authorities disagree: never display a success (ADR-023).
            self._finish(0, f'succès annoncé sur un goal terminé en statut {response.status}')
            return
        self._finish(code, detail)

    def _finish(self, code: Optional[int], detail: str) -> None:
        with self._lock:
            self._goal = None
            self._sequence = replace(
                self._sequence,
                phase=Phase.SUCCEEDED if code == OUTCOME_SUCCEEDED else Phase.FAILED,
                outcome_code=code,
                outcome_detail=detail,
            )
