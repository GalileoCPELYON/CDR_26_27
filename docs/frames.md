# Frames and pose ownership

## Public frames

- `map`: table frame. Origin is the configured table corner; x follows table
  length, y follows table width, and z points upward.
- `odom`: continuous local odometry frame. It may drift but never jumps.
- `base_footprint`: ground-projected planar robot frame.
- `base_link`: robot body frame, rigidly attached above `base_footprint`.
- `laser`: fixed LiDAR frame above `base_link`.

The active HAL is the sole moving-pose authority and publishes the REP-105 tree:

```text
map -> odom -> base_footprint -> base_link -> laser
```

`/odom` uses `nav_msgs/Odometry` with `header.frame_id=odom` and
`child_frame_id=base_footprint`. `odom -> base_footprint` is continuous.
`map -> odom` contains the table correction and may jump after a future wall
recalibration. `robot_state_publisher` owns the fixed transforms from
`base_footprint` downward.

## Simulation-private frames and topics

Gazebo's model-pose odometry publisher emits the actual simulated chassis pose
as `sim_odom` on `/sim/odom_raw`. This is deliberately not the differential-drive
plugin's wheel-integrated estimate: contacts must stop pose progress so the HAL
contract can report `BLOCKED`. On the first sample, the simulation HAL calculates
the transform that maps Gazebo's origin to the configured starting pose in `map`.

The raw `/sim/odom_raw`, `/sim/cmd_vel_raw`, and `/sim/cmd_vel`
interfaces are below the HAL boundary. Higher packages must only consume public
HAL actions, services, `/odom`, and TF.

The real motor firmware must retain two distinct states: continuous local
odometry and the corrected table pose (or equivalent correction transform). The
Pi does not re-run the EKF; it only publishes the firmware state using ROS frame
semantics.
