^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package galileo_interfaces
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

Forthcoming
-----------
* Add InitializePose: declare a hand-placed table pose and its error envelope to the HAL.
* Add CalibrateStart: on-demand start sequence from near the table corner, or
  rerun from the current estimate.
* Add MotionOutcome.CALIBRATION_INCONSISTENT for a contact the sequence rejects.
* Add simulation-private SimPlaceRobot: the operator's hands in Gazebo.
* Replace the reserved, never served SetActuator service with the MoveActuator
  action: actuators and positions named in robot.yaml, closed or open loop.
* Add ActuatorStates, published by the HAL on actuators/state.
* Add MotionOutcome.NO_ROUTE: navigation finds no route clear of the initial stones.
* Add GameState, GameElement and MoveStones: the table the robot believes, from its own actions.
* Add ApproachWall: navigation faces the nearest edge it can dock (ADR-055).
* Breaking: RecalibrateAt gains a mode, zero refused; MODE_NEAREST_WALL lets
  navigation choose the edge. Its feedback names the edge being docked.
* Remove the simulation-private DriveCommand: the motor board's firmware turns
  the wheels in Gazebo and its own right to drive expires (ADR-057).
* Add MotionOutcome.CONTACT_CONFIRMED: the rear limit switches measured the
  contact; Recalibrate docks backwards, ApproachWall turns the back to the edge
  and no longer refuses a loaded robot (ADR-065).
* Add Translate.sensed: a forward approach the gripper's ToF sensors stop,
  correcting one axis on a quarry stack ahead (ADR-066).

0.2.0 (2026-09-11)
------------------
* Breaking ROS contract update: rebuild and restart all participants.
* Add session-bound motion leases and independent expiring safety permissions.
* Add coherent localization state with source stamp, correction revision and error bounds.
* Add consumer revision/session requirements and a route execution deadline.
* Distinguish HAL rejection, transport loss, authority loss and changed localization.
* Report sensorless docking as CONTACT_INFERRED with retained uncertainty.
* Add private sequenced, expiring DriveCommand for the same-host simulation watchdog.

0.1.0 (2026-08-10)
------------------
* Establish common motion outcomes and stable motion action semantics.
* Add observable backend-neutral HAL status.
* Mark recalibration, actuator and LED contracts as reserved and unserved.
