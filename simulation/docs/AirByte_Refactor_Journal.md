## Refactor checkpoint: December 12, 2026

### **Milestone: Establishing a SITL-to-physical PL migration ledger**

**Objective:** Track every substantive change introduced while developing the `sitl_arucoDetector.py`, `sitl_testThreadPL.py`, and controller counterparts, including changes that should **not** propagate to the physical F450 mission. This journal records candidate refactors and the evidence needed to port them safely; it does not mean the physical files have already been modified.

**Source baseline:** Physical `arucoDetector.py`, `testThreadPL.py`, and the existing position/orientation controllers. **SITL work:** `SITLArucoDetector`, synthetic observations, SM control-flow fixes, and the upgraded orientation-controller testing interface. **Integration caveat:** The latest suggested patch was integrated *selectively*, so the exact local implementation of every proposed fix is not independently confirmed.

#### Refactor classification key

- **PORT:** Intended for the physical application after code review and regression tests.
- **EVALUATE:** Potentially useful for physical flight, but depends on architecture, timing, and field behavior.
- **SITL-ONLY:** Keep in simulation counterparts; do **not** copy into the physical perception/flight pipeline.
- **DEFER:** Keep in the backlog; not part of the present integration milestone.

#### Migration register

| ID | Change / affected component | Classification | SITL rationale / evidence | Physical mission action |
| --- | --- | --- | --- | --- |
| R-001 | Replace separate pose-error and stats reads with one immutable `ArucoObservation` snapshot (`arucoDetector.py` / `testThreadPL.py`) | **PORT** | Atomic snapshot carries pose, marker ID, detection status, sequence, timestamp, and same-cycle statistics; avoids mismatched detector cycles. | Define the production observation schema, including distance/range validity and units; migrate both publisher and consumer together. |
| R-002 | Explicit `x_error_cm`, `y_error_cm`, `yaw_error` fields and compatibility aliases | **PORT** | Resolves ambiguous legacy tuples `(x, y, z, yaw)` and the angles-vs-distances distinction. | Preserve image-angle errors in **radians**, spatial errors in **centimeters** or a deliberately selected SI unit, and marker-relative yaw in **degrees**; do not silently relabel `z` as yaw. |
| R-003 | Incrementing observation `sequence` and fresh `monotonic()` publication timestamps | **PORT** | Identifies new samples; supports later stale-data policies and command/observation correlation. | Timestamp actual camera/processed-frame events, not repeated reads of the same cached frame; confirm clock-domain semantics. |
| R-004 | Condition-based `read_observation(after_sequence=..., timeout_s=...)` | **EVALUATE** | `Condition` combines a lock and notification so consumers can wait without busy polling. Synthetic detector-only test succeeded. | Compare with the physical detector's simpler `Lock` polling behavior; change only if waiting for fresh observations benefits the real SM. |
| R-005 | `stop_event.set()` followed by `Condition.notify_all()` | **EVALUATE** | Wakes consumers blocked in `read_observation()` when shutdown is requested. | Adopt if the physical detector uses condition-backed waiting; ordinary `Event` remains sufficient for a lock-only consumer. |
| R-006 | `_snapshot_stats_locked()` shared by the observation publisher and `subscribe_detection_stats()` | **PORT** | Centralizes the original statistics formulas, avoiding a separate stats cycle and duplicated calculations. | Preserve the original first-acquisition and `MISSION_END` policies, ensure one counter update per processed frame, and test rolling-window behavior. |
| R-007 | Single-writer `_record_detection()` and `MISSION_END` freeze | **PORT** | A draft synthetic publisher had bypassed `_record_detection()` by updating counters directly; the proposed fix preserves one counting policy. | Prevent duplicate counting and post-touchdown misses; verify what counts as an actual *new camera frame*. |
| R-008 | Preserve `PLState`, `set_PLState()`, `get_PLState()` and the recognizable `precision_landing()` state handlers | **EVALUATE** | Maintains parity with the physical counterpart and supports incremental SITL testing. | Eventually move canonical SM state ownership out of the detector, but avoid destabilizing field-proven code during this milestone. |
| R-009 | Use `continue` for state progression; reserve `break` for intentional loop termination | **PORT** | A `break` after `SEARCHING → ORIENTATION_ALIGN` exited the entire loop and prevented yaw execution. | Audit all state branches for unintended exits, repeated actions, and state-enter semantics. |
| R-010 | Execute `align_orientation_detailed()` once per alignment attempt; propagate its result | **PORT** | Separate +20° SITL yaw test verified heading convergence; avoids issuing repeated yaw commands on every main-loop iteration. | Preserve the distinction between vehicle-heading convergence and fresh marker-relative yaw alignment before allowing descent. |
| R-011 | Structured controller command lifecycle: issued, accepted/observed, goal verified | **DEFER** | Design policy established; comprehensive ACK correlation and post-command observation verification not complete. | Implement as a common controller/SM contract after initial position-controller SITL experiments. |
| R-012 | Require LAND request and authoritative completion indication; avoid force-disarm based on altitude alone | **PORT** | Previous outer `finally` waited for disarm without requesting LAND; relative-home altitude is not touchdown proof. | Develop physical `VERIFY_LANDING` policy using appropriate ArduPilot state, range data, and confirmed disarm. |
| R-013 | Synthetic `ArucoMarker`/`SyntheticObservation` injection and deterministic 10 Hz worker | **SITL-ONLY** | Allows reproducible 0 cm X/Y, ±20° yaw scenarios with no camera. | Do not substitute for actual OpenCV/ArUco perception in flight; preserve only the common *observation interface*. |
| R-014 | Skip `POSITION_ALIGN` and call `PRECISION_DESCENT` as ordinary LAND | **SITL-ONLY** | Narrows the first integration test to target acquisition, yaw command, and safe termination. | Physical mission still needs Precision Loiter, real alignment guards, and precision-descent policy. |
| R-015 | Use EKF-derived `global_relative_frame.alt` for SITL takeoff-height threshold | **SITL-ONLY** | The Iris launch used for initial tests did not provide usable DroneKit rangefinder distance. Relative-home altitude can establish a provisional takeoff threshold. | **Do not** replace physical downward range with this estimate for AGL clearance or final touchdown checks; restore/add lidar when simulated peripherals arrive. |
| R-016 | Eliminate camera, OpenCV, calibration-file, and physical `LANDING_TARGET` dependencies from the synthetic detector | **SITL-ONLY** | Stage 4–5 tests isolate command and SM logic from sensor processing. | Retain real camera acquisition, calibration and target messages in the physical mission. |
| R-017 | Change-only versus every-message observations and `RC_CHANNELS` event listeners | **DEFER** | RC readback is planned for the next position-controller test. | Verify telemetry freshness and RC override semantics before porting any RC verification helper. |
| R-018 | 150-sample / 90% confidence gate; marker-switch window reset; stale target and HOLD handling | **DEFER** | Current synthetic success scenario intentionally bypasses acquisition and loss stress tests. | Preserve production reliability behavior and test the true policy with real frame/observation semantics before changing it. |
| R-019 | Dedicated AirByte SITL `.parm` overlay and simulation-specific CLI guards | **SITL-ONLY** | Keeps Iris parameters separate from upstream Gazebo assets and limits accidental test invocation. | Maintain physical Pixhawk/F450 parameter profiles separately; compare relevant shared values, do not copy entire SITL tuning. |

#### Explicitly excluded from a physical port

The simulation's *synthetic data generator*, hardcoded marker poses/angles, skipping of lateral control, lack of `LANDING_TARGET` messages, land-only descent, loopback UDP assumptions, and use of home-relative EKF altitude **as a substitute for missing simulated range data** are all test conveniences. None should silently replace flight-proven hardware behavior.

#### Regression and migration policy

1. **Baseline:** Save a commit/diff of each working SITL change and the corresponding physical source before porting.
2. **Source-of-truth:** For each `PORT` item, identify its physical publisher, consumer, and unit/coordinate conventions. Avoid copying the entire SITL module in place of the physical one.
3. **Unit tests:** Verify observation immutability and sequence semantics, single-frame statistics updates, marker handoff, state entry/exit behavior, and controller result propagation without aircraft hardware.
4. **SITL regression:** Rerun the successful synthetic acquisition/yaw/LAND scenario and the forthcoming RC7 command-verification sequence.
5. **Hardware gate:** Only after interface and flight-safety review should any change alter the physical F450 mission. Record its own bench/field evidence and rollback commit.

#### Next refactor checkpoint

Porting is **not yet approved**. Update the ledger after the position controller is exercised in SITL: record effective `RC7_OPTION`, live `RC_CHANNELS`, DataFlash `RCIN.C7` / `RCI2.OMask`, LOITER and throttle-override safety, and the override-release behavior. Categorize new changes as `PORT`, `EVALUATE`, `SITL-ONLY`, or `DEFER` rather than treating every passing simulator modification as a production improvement.

**Checkpoint classification:** First migration ledger drafted; synthetic-observation architecture is a strong physical-port candidate, but no physical migration or new F450 flight validation is claimed.
