**Galileo ROS architecture review — 11 September 2026**

Reviewed commit: `de13a56` (`feat(navigation): implémenter le recalage mur et les waypoints`). Scope: all nine ROS packages, public interfaces, simulation assets, launch composition, configuration, tests, CI, and the architecture/ADR/roadmap documents. This is the historical pre-fix review; its line references describe that commit. The subsequent implementation and validation are tracked in [stack_hardening.md](stack_hardening.md).

**Assessment**

The foundation has useful boundaries: backend-independent motion actions, separate simulation and hardware bringups, one public TF authority, pure control logic, explicit unavailable capabilities, and independent command-loss protection. Preserve those choices.

The main risk is that the contracts describe normal behavior more precisely than loss of authority, uncertain observations, and recovery. Adding perception and a behavior tree before resolving these gaps would spread assumptions across several layers. Identical ROS message types alone will not guarantee an interchangeable simulation and CAN backend.

P1 below means fix before autonomous integration or hardware adoption. P2 means resolve while extending the relevant capability. These are review priorities, not statements that the current software-only POC is deployed on hardware.

**Confirmed defects and contract gaps**

1. **P1 — Emergency-stop inhibition and command publication are not atomic.**

   Evidence: [command publication](/Users/maxime/Developer/Apps/Galileo/CDR_26_27/ros2_ws/src/galileo_hal_sim/galileo_hal_sim/hal_sim_node.py:1025) and [e-stop callback](/Users/maxime/Developer/Apps/Galileo/CDR_26_27/ros2_ws/src/galileo_hal_sim/galileo_hal_sim/hal_sim_node.py:883).

   The motion thread reads `_estopped` and the generation under `_state_lock`, then releases that lock before publishing. A valid interleaving is: motion checks “allowed”; e-stop engages and publishes zero; motion publishes its earlier nonzero command. The generation counter protects subsequent iterations, but not this command already in flight through the callback.

   A deterministic threaded probe using the original method body produced `[0.0, 0.4]` after engagement, with `_estopped=True`. This proves publication ordering, not a measured physical stopping distance. The watchdog sees the later command as fresh; it does not independently latch the e-stop.

   **Change:** serialize the final inhibition decision with output ordering, ideally through one command-output authority. Carry the stop/epoch semantics down to the backend gate. Add a regression that forces precisely this interleaving and asserts that no nonzero command follows the acknowledged stop until rearming.

2. **P1 — Recalibration mistakes any docking stall for the requested wall.**

   Evidence: [contact classification](/Users/maxime/Developer/Apps/Galileo/CDR_26_27/ros2_ws/src/galileo_hal_sim/galileo_hal_sim/recalibration.py:92), [reach admission](/Users/maxime/Developer/Apps/Galileo/CDR_26_27/ros2_ws/src/galileo_hal_sim/galileo_hal_sim/recalibration.py:68), and [correction application](/Users/maxime/Developer/Apps/Galileo/CDR_26_27/ros2_ws/src/galileo_hal_sim/galileo_hal_sim/hal_sim_node.py:776).

   `BLOCKED` unconditionally becomes `CONTACT`. Neither the traveled approach nor an independent observation establishes that the obstruction is the requested wall, or that the chassis is flush against it. An opponent, game object, wheel obstruction, or one-corner contact can therefore produce a successful false localization fix.

   Reproduction using current configuration: a robot at `x=0.500 m` is allowed to approach the west wall. If blocked there, the correction sets `x=0.125 m`: **37.5 cm of invented position correction**. This is a logic reproduction; no physical obstacle experiment is claimed.

   **Change:** define eligible docking regions, a plausible contact window based on localization uncertainty, and evidence for alignment. Reject ambiguous contacts without correcting TF. An odometry-only stall cannot conclusively identify a wall: if that certainty is needed, mechanical/contact sensing or another independent observation must be considered. Include early obstruction, off-angle contact, and motor failure in acceptance tests.

3. **P1 — Navigation deadlines cannot resolve an unresponsive HAL.**

   Evidence: [future wait loop](/Users/maxime/Developer/Apps/Galileo/CDR_26_27/ros2_ws/src/galileo_navigation/galileo_navigation/navigation_node.py:309) and [cancellation drain](/Users/maxime/Developer/Apps/Galileo/CDR_26_27/ros2_ws/src/galileo_navigation/galileo_navigation/navigation_node.py:292).

   Expiration merely sets `timed_out=True`; the loop still needs the future to complete. Goal-response waiting has no handle to cancel, and cancellation draining explicitly waits forever. A hung HAL/action callback or lost response can leave the route occupied indefinitely, even after the client cancels. The normal launch stops the system on process exit, which mitigates a crash, but does not detect a live process whose callback or transport stops responding.

   The probe remained blocked at fifteen times its deadline with cancellation already requested; it returned only after the test explicitly completed the future.

   **Change:** retain the sensible rule that an uncertain motion must not release ownership. Add a bounded transition to a fault/inhibited state, an independent stop or expiring motor-authority lease, and explicit reconciliation against a backend session and goal ID. Only allow new motion after safe recovery. Simply breaking the wait loop would introduce an orphaned-motion defect.

4. **P1 — Navigation exceptions bypass delegated-goal cleanup.**

   Evidence: [exception/finally boundary](/Users/maxime/Developer/Apps/Galileo/CDR_26_27/ros2_ws/src/galileo_navigation/galileo_navigation/navigation_node.py:186) and [delegated goal handle](/Users/maxime/Developer/Apps/Galileo/CDR_26_27/ros2_ws/src/galileo_navigation/galileo_navigation/navigation_node.py:257).

   The accepted HAL handle exists only inside `_drive_waypoint`. If a result-client or cancellation operation raises while the lower goal is still active, `_execute_route` aborts and unconditionally frees `_route_active`; it has no handle with which to stop or reconcile the delegated motion. The HAL can continue its current waypoint. Its per-motion lock prevents two simultaneous HAL actions, but does not make navigation's completed result truthful about ownership.

   Fault injection after acceptance returned `INTERNAL_ERROR`, freed the route, and made **zero cancellation calls**.

   **Change:** own the pending request and accepted handle in a route-level transaction object. Apply the same bounded stop/reconciliation policy on exceptions as on timeout and cancellation.

5. **P1 — Repeated old odometry can be classified as fresh.**

   Evidence: [raw odometry ingestion](/Users/maxime/Developer/Apps/Galileo/CDR_26_27/ros2_ws/src/galileo_hal_sim/galileo_hal_sim/hal_sim_node.py:380) and [nonpositive elapsed handling](/Users/maxime/Developer/Apps/Galileo/CDR_26_27/ros2_ws/src/galileo_hal_sim/galileo_hal_sim/odometry.py:58).

   The estimator ignores a nonpositive time increment, but its caller still updates `_pose_monotonic`, replaces the source stamp, and clears the invalid flag. Repeated frozen sensor messages can therefore keep the HAL apparently healthy without a new measurement. A backward stamp also changes the baseline for the next integration interval.

   The probe made a ten-second-old measurement appear fresh again by delivering exactly the same timestamp. On a recalibration, such a frozen stream can combine with the stall/contact defect to produce an invalid correction.

   **Change:** distinguish transport receipt age from age of the last accepted, advancing measurement. Reject duplicates/out-of-order samples without renewing measurement freshness. Treat a source time reset as a session/reset event that stops motion and reinitializes estimation explicitly.

6. **P2 — Navigation accepts stale TF and cannot identify a post-recalibration snapshot.**

   Evidence: [pose lookup](/Users/maxime/Developer/Apps/Galileo/CDR_26_27/ros2_ws/src/galileo_navigation/galileo_navigation/navigation_node.py:138) and [publication revision tracking](/Users/maxime/Developer/Apps/Galileo/CDR_26_27/ros2_ws/src/galileo_hal_sim/galileo_hal_sim/hal_sim_node.py:395).

   `_table_pose` requests the latest cached transform and discards its timestamp. Successful lookup is treated as sufficient for readiness, admission, and planning. With the actual ROS libraries, a buffer containing only transforms stamped at second 1 still produced an accepted pose.

   Separately, publishing a corrected TF before returning the action result does not establish that another node has processed that TF before processing the result: action results and TF use separate communication paths. The correction revision remains private, so a caller cannot request “the pose at or after the recalibration I just completed.” The existing publication barrier is useful but weaker than its comment suggests.

   **Change:** expose timestamp/session/correction revision with localization state, include the relevant revision or measurement reference in recalibration completion, and require consumers to observe it before planning. Check measurement freshness in the correct clock domain.

   ROS actions use separate services and topics; cancellation acknowledgement also differs from terminal completion. See the [official ROS 2 action design](https://design.ros2.org/articles/actions.html).

7. **P2 — HAL rejection is misreported as an obstacle.**

   Evidence: [rejection mapping](/Users/maxime/Developer/Apps/Galileo/CDR_26_27/ros2_ws/src/galileo_navigation/galileo_navigation/navigation_node.py:276) and [HAL admission causes](/Users/maxime/Developer/Apps/Galileo/CDR_26_27/ros2_ws/src/galileo_hal_sim/galileo_hal_sim/hal_sim_node.py:566).

   Navigation converts every rejected waypoint to `BLOCKED`, although rejection can mean e-stop, stale odometry, fault, another active primitive, or an invalid target. A future behavior tree could attempt obstacle recovery for a system fault or an active stop. This is not propagation of a HAL result: a rejected action goal has no user-defined terminal outcome to propagate.

   **Change:** add an honest `HAL_REJECTED`/admission-failure outcome now. If exact causes are needed, design a structured, goal-correlated admission mechanism; reading the latest status separately cannot prove the cause of a particular rejection. The probe confirmed the current unconditional `BLOCKED` mapping.

8. **P2 — Localization uncertainty is missing from the public contract.**

   Evidence: [odometry output](/Users/maxime/Developer/Apps/Galileo/CDR_26_27/ros2_ws/src/galileo_hal_sim/galileo_hal_sim/hal_sim_node.py:422) and [HalStatus](/Users/maxime/Developer/Apps/Galileo/CDR_26_27/ros2_ws/src/galileo_interfaces/msg/HalStatus.msg:9).

   Both odometry covariance arrays remain at their default zeros despite deliberately injected drift. There is no separate global-pose uncertainty, last successful contact, correction revision, or confidence-validity field. TF conveys transforms, not confidence. The planned localization orchestrator therefore lacks the data needed to decide when to recalculate, which wall would help, or whether a precision task is feasible.

   **Change:** define honest uncertainty/validity semantics for local odometry, and a separate table-localization state with per-axis uncertainty, observation age, correction revision, and source/session. A wall should reduce uncertainty only in the constrained degrees of freedom. Keep the HAL/firmware as estimator authority; publishing its confidence does not require another EKF on the Pi.

9. **P2 — Backend-independent geometry validation encodes simulator construction limits.**

   Evidence: [cross-constraints](/Users/maxime/Developer/Apps/Galileo/CDR_26_27/ros2_ws/src/galileo_config/galileo_config/configuration.py:257).

   The shared loader requires caster radius to equal drive-wheel radius because the provisional URDF mounts both at the same height. It also uses wheel radius as the lower chassis/contact height. These are properties of this model, not general constraints of a real differential robot: a smaller caster on a different mounting height is valid.

   **Change:** model mounting height, ground clearance, and contact-face geometry explicitly; derive URDF geometry from them. Keep simulator-specific limitations in simulation validation. Otherwise a valid mechanical revision will require changing shared assumptions or falsifying `robot.yaml` before the advertised HAL swap.

**Architectural decisions to make before the next capabilities**

These are extension risks, not claims that the deliberately deferred perception, strategy, CAN, or actuator packages should already exist.

| Future capability | Pressure on today's architecture | Smallest useful contract decision |
|---|---|---|
| Perception-driven stopping | A reserved `PREEMPTED` enum is not a preemption protocol. Normal action cancellation produces `CANCELED`. There is no reason-specific admission inhibit. | Define a HAL-enforced safety input with cause, validity/expiry, and release ownership. Apply it to every motion primitive, including rotation, reverse, and docking. |
| Match start/end and BT recovery | A live HAL heartbeat proves the controller is running, not that match/strategy still authorizes motion. A single software e-stop Boolean cannot safely represent several independent inhibit sources. | Separate physical stop, software stop, match permission, sensor validity, and recoverable faults. Require all necessary permits; clearing one cause must not clear another. Enforce match/owner expiry independently of a blocked navigation callback. |
| Automatic recalibration and manual recovery | `_route_active` belongs to navigation; `_motion_reserved` belongs to one HAL action. Another client can win the slot between waypoints or between contact and backoff. | Define ownership across the complete maneuver, with parent goal correlation and a recoverable lease/session. Treat approach-contact-backoff as one owned sequence. |
| Safe obstacle avoidance | The documented perception role mentions interrupting `GoToPose`, but an opponent can also be struck during rotation, reverse, or recalibration. A high LiDAR observes a slice/mast, not the complete opponent footprint or low objects. | Publish motion intent and its footprint/envelope for every primitive. Combine a field obstacle model, conservative opponent extent, sensor freshness, localization error, and braking margin. A docking exception should be confined to its approved corridor. |
| Grippers, carried objects, deployment mechanisms | Fixed radius, fixed front contact offset, and `SetActuator(id, float)->bool` do not describe an extended mechanism, confirmed grasp, or completion of a long movement. | Define actuator units/capabilities and measured state; use cancellable actions when completion takes time. Associate motion limits and collision/contact geometry with confirmed mechanism/payload state. |
| Precision placement and faster travel | Every `NavigateTo` is forward waypoint execution with fixed tolerances and backend speed limits. There is no requested accuracy, reverse preference, payload profile, or total route/match budget. | Add only mission-level constraints demonstrated by scenarios. Keep PID tuning backend-owned. Consider a distinct path action if continuous travel becomes valuable; ROS actions can still remain the public boundary. |
| Simulation replay and heavier scenes | HAL/navigation use wall-clock nodes while public pose stamps use simulation time. The current latest-TF lookup hides this mismatch. Progress windows also depend on wall time, so slow simulation changes apparent motion progress. | Use ROS time for externally timestamped data and explicitly steady time for safety leases/deadlines. Define pause/reset/slow-simulation behavior and test it. ROS explicitly supports separating these clocks: [clock design](https://design.ros2.org/articles/clock_and_time.html). |
| CAN backend and MCU reset | The CAN document already lists transactions, sessions, retries, and capabilities, but frame IDs/layouts remain a template. Pose and map correction will arrive separately unless correlated. | Specify a complete command transaction before firmware coding: version, goal/parent IDs, boot epoch, expiry, idempotency, cancel/stop acknowledgement, terminal retention, and coherent odom/correction sample revisions. Generate protocol and configuration fingerprints together. |
| Multiple simulation instances or robot tools | Absolute action/topic names, fixed model name, and fixed TF frame IDs prevent simple namespace isolation. Main-robot-only is valid today; testing two full instances is a likely later need. | Make names relative with explicit namespace/frame configuration and isolated Gazebo transport names; preserve the present root names by default. |
| Reproducible deployment | The Docker base is digest-pinned, but apt-installed ROS/Gazebo packages remain floating; CI builds arm64 images but runs functional tests on the normal Ubuntu runner architecture. | Record the tested final image digest and dependency manifest; execute relevant acceptance on the target architecture before hardware qualification. |

A useful logical ownership model is:

```mermaid
flowchart TD
  M[Match permission and deadline] --> S[Strategy: mission selection]
  S --> N[Navigation: route planning]
  S --> R[Recalibration sequence]
  N --> A[Motion ownership and HAL admission]
  R --> A
  P[Perception: obstacles and sensor validity] --> G[Safety permits and inhibit causes]
  M --> G
  G --> A
  A --> H[Simulation or CAN backend]
  H --> D[Drive-level stop and expiring authority]
  H --> L[Pose, uncertainty, session and correction revision]
  L --> N
  L --> R
```

These are responsibilities, not a request to create one ROS package per box. Existing packages can implement the first version.

**Validation and acceptance priorities**

The review's six isolated failure probes execute the original Python method bodies/pure modules with recording stand-ins for ROS entities. They demonstrate control flow, ordering and fault handling, not DDS timing or mechanical behavior. An additional old-TF probe used the actual ROS libraries and the actual navigation method in Docker.

Probe output:

```text
ESTOP_RACE: publication order [0.0, 0.4], estopped=True
DUPLICATE_ODOM: ten-second-old sample becomes fresh again
FALSE_CONTACT: x=0.500 -> x=0.125, invented correction 0.375 m
UNBOUNDED_WAIT: still waiting at 15x deadline after cancellation
ORPHANED_GOAL: route freed after error, cancellation calls=0
REJECTION_COLLAPSE: every rejected waypoint -> BLOCKED
OLD_TF_ACCEPTED: pose returned from transforms stamped at second 1
```

Full-suite validation: clean Release build succeeded for all nine packages. `colcon test` and `colcon test-result --verbose` completed successfully: **136 tests, 0 errors, 0 failures, 0 skipped**, including headless HAL acceptance and the waypoint routine on both yellow and blue sides. Test execution took approximately 4 minutes 17 seconds. This establishes that the existing suite passes while the additional fault probes expose cases it does not cover.

The run also reproduced the already documented `ros_gz_bridge` SIGSEGV during shutdown after SIGINT. These occurred during teardown, and the subsequent simulation runs and final checks passed. This review does not claim to have diagnosed that dependency defect.

The source mount is read-only; the clean build and tests run against a copied workspace inside a temporary container. The local existing `galileo-ci` image is used; this does not claim a fresh rebuild of the Dockerfile's apt layer or new rosdep resolution.

The next regression scenarios should target the gaps rather than repeat the successful waypoint routine:

- Forced e-stop/publication interleaving, repeated engage/clear, and late old commands.
- Frozen, delayed, reordered and reset odometry; invalid quaternions; slow and paused simulation.
- Recalibration blocked before the wall, one-corner contact, and contact with stale sensing.
- HAL process alive but action future never resolving; result/cancel transport exceptions; strategy disappearance.
- Recalibration result observed before updated TF, and pose confidence after each contact.
- Conflicting route/recalibration/manual clients and a match deadline during an unsettled cancel.
- Perception loss during every primitive and with an extended mechanism.
- Eventually, CAN delayed acknowledgements, duplicate commands, reboot during motion, and mixed-revision pose telemetry.

Implement findings 1–5 first. Define motion ownership, inhibit causes, localization confidence, and time semantics before coupling perception and strategy to the present interfaces. Freeze the firmware transaction contract only after these observable behaviors are testable in simulation.
