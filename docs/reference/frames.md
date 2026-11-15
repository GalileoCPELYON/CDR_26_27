# Frames and pose ownership

## Public frames

- `map`: table frame. Origin is the configured table corner; x follows table
  length, y follows table width, and z points upward.
- `odom`: continuous local odometry frame. It may drift but never jumps.
- `base_footprint`: ground-projected planar robot frame, origin on the wheel
  axis, the centre the robot turns about. The HAL publishes in it what the
  robot occupies, a held stack included: `robot/load` (`LoadState`) and, for
  RViz, `robot/footprint` (`geometry_msgs/PolygonStamped`) (ADR-047).
- `base_link`: robot body frame, rigidly attached above `base_footprint`.
- `laser`: fixed LiDAR frame above `base_link`. `scan`
  (`sensor_msgs/LaserScan`) is expressed in it: angle 0 along its x axis,
  angles increasing counter-clockwise, one full turn per message.

The active HAL is the sole moving-pose authority and publishes the REP-105 tree:

```text
map -> odom -> base_footprint -> base_link -> laser
```

`/odom` uses `nav_msgs/Odometry` with `header.frame_id=odom` and
`child_frame_id=base_footprint`. `odom -> base_footprint` is continuous.
`map -> odom` contains the table correction and **jumps on every successful wall
recalibration or pose declaration** (`localization/initialize`); it is the only
public transform allowed to jump, which is what
lets a consumer measure the error a contact removed from a single continuous
odometry sample. `robot_state_publisher` owns the fixed transforms from
`base_footprint` downward.

## Simulation-private frames and topics

Gazebo's model-pose odometry publisher emits the actual simulated chassis pose
as `sim_odom` on `/sim/odom_raw`, for the tests and the computed scan of the
simulated opponents only.

**This ground truth is never republished.** The motor board's firmware, which
drives the wheels in Gazebo (ADR-054, ADR-057), reads casters and a gyro that
are wrong as `galileo_sim_motors/config/sensors.yaml` says, and its EKF learns
what it can of them, so the public estimate exhibits caster-scale and gyro
drift. This provisional model is not a complete real-sensor error model. The estimate starts at the origin of `odom`, and `map -> odom`
carries the configured starting pose until a `Recalibrate` corrects it or an
operator declares where the robot was placed.
Consumers above the HAL therefore see a robot that is progressively wrong about
where it is — which is the only honest way to develop navigation and strategy
before the real chassis exists.

The table borders are modelled **outside** the play area, so a wall's inner face
coincides exactly with the `field.yaml` boundary and the corrected pose follows
from the configuration alone, with no hidden thickness term (ADR-020).

The LiDAR is not behind the HAL: it is wired to the Pi. In simulation the
public `scan` is either computed from the ground truth against the simulated
opponents (`galileo_sim_opponents`, the default), or rendered by Gazebo and
bridged from `/sim/scan` (`lidar:=rendered`). Both use the name and frame the
real driver will use. `perception/obstacles` is expressed in `map`.

The gripper plate is the `lift` link, on the prismatic `lift_joint` from
`base_link` (ADR-044). No public `joint_states` is published yet, so
`robot_state_publisher` does not broadcast it. In simulation, the actuator
board's firmware runs inside Gazebo (ADR-070) and publishes each mechanism on
the Gazebo topic `/sim/actuators/<name>`, never bridged to ROS: the lift and
plate joints and the suction circuits follow it. A value is sent when it
changes; Gazebo holds the last one. The HAL publishes the board's measures of
the lift and the plate on `joint_states`.

The raw `/sim/odom_raw`, `/sim/cmd_vel_raw`, `/sim/cmd_vel` and
`/sim/actuators/<name>` interfaces are below the HAL boundary. Higher packages consume public HAL
actions, services and `localization/state`. `/odom` and TF remain available for
standard ROS consumers; navigation uses the coherent state message and checks
both source age and monotonic reception age.

The real motor firmware must retain two distinct states: continuous local
odometry and the corrected table pose (or equivalent correction transform). The
Pi does not re-run the EKF; it only publishes the firmware state using ROS frame
semantics.


## Session, uncertainty and namespaces (v0.2)

`localization/state` contains the table pose and `map_from_odom` from one sample,
with source stamp, backend session, correction revision and planar error bounds.
A recalibration result is a publication barrier; clients must still observe the
returned session/revision themselves before using it. Sensorless corrections
move the nominal pose but preserve the prior error envelope. Their evidence is
`CONTACT_INFERRED`, never confirmed wall identity or exact heading.

`namespace:=team/robot` prefixes topics and frames (`team/robot/map`, etc.),
remaps `/clock`, `/tf` and `/tf_static`, and isolates Gazebo through a partition.
This supports independent simulator instances, each with its own world and
clock; it is not a shared-world multi-robot simulation.

Public timestamps use ROS measurement time. Deadlines and freshness watchdogs
use steady time. A source-clock reset is a session fault, not a new increment
that can silently update the old pose.
