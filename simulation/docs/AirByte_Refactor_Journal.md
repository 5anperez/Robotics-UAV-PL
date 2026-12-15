# AirByte Robotics 🚁 Migration & Refactor Record

## Journal Start: December 12, 2026

### **Milestone: Establishing a SITL-to-physical PL migration ledger**

**Objective:** Track every substantive change introduced while developing the `sitl_arucoDetector.py`, `sitl_testThreadPL.py`, and controller counterparts, including changes that should **not** propagate to the physical F450 mission. This journal records candidate refactors and the evidence needed to port them safely; it does not mean the physical files have already been modified. Without a migration record, it would be remarkably easy to forget which improvements should eventually reach the physical drone and which were simply conveniences introduced for SITL.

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

## Refactor checkpoint: December 12, 2026

### **Milestone: Synthetic Perception Architecture and State Machine Refactoring**

**Objective:** Document software changes introduced during SITL development and establish a controlled migration strategy for applying suitable improvements to the physical AirByte precision-landing application.

The simulation counterparts must remain sufficiently similar to their physical implementations to support incremental development, debugging, and eventual integration.

Not every simulation modification should be transferred to the physical aircraft.

#### Refactor classification

| Classification | Meaning |
| --- | --- |
| **PORT** | Intended for integration into the physical application following testing. |
| **EVALUATE** | Potentially useful, but requires further architectural analysis. |
| **SITL-ONLY** | Simulation-specific behavior that should not replace physical functionality. |
| **DEFER** | Planned improvement that is not required for the current milestone. |

#### 1. Unified observation architecture

**Classification:** PORT

**Affected components:**
- `arucoDetector.py`
- `testThreadPL.py`
- `sitl_arucoDetector.py`
- `sitl_testThreadPL.py`

**Original implementation:**

The physical detector stores and publishes pose errors and detection statistics through separate methods and data structures.

Although these operations are individually synchronized, the main thread can retrieve pose estimates and statistical information originating from different detection cycles.

**New implementation:**

The SITL detector publishes immutable `ArucoObservation` snapshots containing pose errors, detection statistics, marker information, timestamps, and observation sequence numbers.

**Advantages:**

- Consistent perception snapshots.
- Explicit coordinate units.
- Improved synchronization between producer and consumer.
- Reduced ambiguity in state-transition authorization.
- Foundation for freshness and stale-data detection.
- Easier substitution between synthetic and physical perception sources.

**Physical migration requirement:**

Adapt the physical detector to publish the unified observation structure and modify the physical state machine to consume it.

Preserve the actual camera, OpenCV detection, marker-selection, and landing-target functionality.

**Status:** Implemented in the synthetic detector; physical migration pending.

#### 2. Condition-based observation synchronization

**Classification:** EVALUATE

**Original implementation:**

The detector uses `Lock` objects to protect shared state and provide synchronized access to observations and detection statistics.

**New implementation:**

The synthetic detector uses `Condition` to coordinate observation publishing and consumption.

The main thread can request an observation newer than a previously received sequence number.

The detector signals waiting consumers whenever a new observation becomes available.

**Advantages:**

- Consumers can wait efficiently for fresh observations.
- Reduced need for continuous polling.
- Explicit notification during detector shutdown.
- Supports future observation freshness policies.

**Physical migration requirement:**

Determine whether the physical application's consumption pattern benefits from condition-based waiting.

The original `Lock` implementation remains valid when callers only require the most recent available observation.

**Status:** Operational in SITL; physical adoption undecided.

#### 3. State-machine control-flow correction

**Classification:** PORT

**Affected component:** `testThreadPL.py`

**Finding:**

Using `break` after a state transition terminates the enclosing processing loop rather than advancing to the next state handler.

This prevented execution of the orientation controller in the initial SITL integration.

**Modification:**

Use appropriate loop-continuation behavior after a successful state transition.

Reserve loop termination for intentional mission completion or exceptional conditions.

**Physical migration requirement:**

Audit every state handler for premature loop termination, accidental repeated controller execution, and unintended state resets.

**Status:** Corrected in the proposed SITL patch; relevant changes selectively integrated and reported working.

#### 4. Controller invocation and result propagation

**Classification:** PORT

**Finding:**

Controllers must not execute repeatedly simply because the main state-machine loop continues running.

Furthermore, command transmission and successful completion are separate outcomes.

**Modification:**

Execute the orientation controller once per authorized alignment attempt and inspect its returned result.

The controller verifies vehicle-heading convergence. The state machine determines whether that evidence permits progression.

**Physical migration requirement:**

Adopt structured controller results and explicit command-attempt ownership.

Retain fresh marker-relative observations as a separate requirement for final alignment verification.

**Status:** Orientation-controller behavior validated in a separate SITL yaw flight; comprehensive SM verification remains under development.

#### 5. Simulation-specific altitude source

**Classification:** SITL-ONLY

**Original implementation:**

The physical precision-landing application uses a downward-facing rangefinder to estimate distance to the surface.

**SITL implementation:**

The current Iris simulation does not provide the required DroneKit rangefinder measurement.

For preliminary takeoff checks, the simulation uses:

`vehicle.location.global_relative_frame.alt`

This is an EKF-derived altitude relative to the home reference.

**Important distinction:**

Altitude relative to home is not equivalent to distance above the terrain immediately beneath the aircraft.

Consequently, this substitution must not be transferred blindly to the physical mission.

**Physical migration requirement:**

Preserve the physical rangefinder-based measurement path.

When simulated lidar is introduced, restore the appropriate range-dependent functionality in SITL.

**Status:** Simulation-specific substitution; physical migration not recommended.

#### 6. Synthetic perception and simulated alignment

**Classification:** SITL-ONLY

The synthetic detector replaces real camera measurements with deterministic observations.

The current test scenario assumes the aircraft is laterally aligned with the target while a nonzero yaw correction remains.

This allows the state machine to bypass position alignment and exercise the orientation controller.

The current `PRECISION_DESCENT` test also uses ordinary LAND rather than vision-guided precision descent.

These simplifications isolate application logic from the perception system.

**Physical migration requirement:**

Retain the actual detector, Precision Loiter functionality, and MAVLink landing-target pipeline.

Only the standardized observation interface should migrate from the synthetic architecture.

#### 7. Deferred refactors

**Classification:** DEFER

The following improvements remain in the development backlog:

- Observation freshness enforcement and post-command timestamp correlation.
- Full controller command-lifecycle management.
- Marker-switch detection-window reset.
- Target-loss and recovery policies.
- Stable-alignment verification.
- Integration of the position controller.
- Complete state-machine ownership separation.
- Physical-mission regression testing after migration.

These changes should be introduced incrementally and validated independently.

#### Migration policy

Before integrating any simulation-derived improvement into the physical application, preserve the existing working source, identify affected interfaces, execute appropriate unit and SITL regression tests, and document the physical testing required.

The successful operation of a synthetic test is not sufficient evidence that the same implementation is safe for physical flight.

#### Next checkpoint

The next refactor checkpoint will document the SITL position controller, including LOITER mode transitions, throttle override behavior, Precision Loiter AUX activation, RC-channel verification, and override-release semantics.

**Checkpoint classification:** Observation architecture identified as a physical-mission refactor candidate; thread synchronization under evaluation; SITL-only substitutions documented; physical migration pending.

## Refactor checkpoint: December 15, 2026

### Proposed entries for the *next* checkpoint (not yet validated)

**State:** Planned / pending experiments, not completed migrations.

- **Common controller results, PORT after SITL validation.** Consolidate `OrientationStatus`/`PositionStatus` into a shared `AlignmentStatus`, and `OrientationResult`/`PositionResult` into a common `AlignmentResult` with state-specific evidence fields. Keep distinct semantics for vehicle-heading alignment vs AUX-input activation.
- **DroneKit centralization, EVALUATE.** Replace duplicate polling with actual `modernizeMaster` `wait_for`, `wait_for_armable`, `wait_for_mode`, and (after semantic testing) `wait_for_alt` / `wait_simple_takeoff`. Note `wait_for_mode` sets the mode, `wait_for` raises `TimeoutError` and returns `None`, and zero timeout is effectively unbounded in this branch.
- **SM/controller configuration ownership, EVALUATE.** SM owns `.parm` overlay and verifies `RC7_OPTION=39` before issuing a POSITION_ALIGN attempt; controller verifies requested command execution. No duplicate parameter mutations inside controller.
- **RC-input baseline, PORT after policy design.** Capture pre-override RC3/RC7 readings per attempt in `PositionResult` for evidence. Do **not** blindly restore sampled PWM values: release using `None`, and verify the effective fallback RC inputs.
- **Autonomous-mode handoff, PORT before physical test.** Confirm GUIDED or another safe autonomous mode **before** releasing RC3; on handoff failure preserve overrides and invoke the owning mission's recovery policy. Evaluate explicit RC7-low AUX deactivation as a separate operation; releasing a high override does not guarantee AUX is off.
- **RC override timeout/keepalive, DEFER.** Measure `RC_OVERRIDE_TIME` in SITL with P07. `-1` prevents timeout but can leave overrides active after a companion/link failure; favor bounded timeout plus safe refresh/cleanup for physical tests. Preserve tested physical configuration until reviewed.
- **RC channel monitoring, EVALUATE.** Use `RC_CHANNELS` message readback (stage 2). Verify `RCI2.OMask` via DataFlash separately (stage 3); do not claim the mask is exposed by `modernizeMaster`.
- **ChannelsOverride channel isolation, EVALUATE.** `modernizeMaster` constructs 8-field MAVLink messages with zeros in unspecified channel slots, which means *release* in channels 1–8. Consider whether preserving overrides set by other components requires a distinct API behavior using UINT16_MAX for "ignore".
- **Physical/SITL constraints, SITL-ONLY.** Keep synthetic X/Y and yaw observations, EKF altitude vs rangefinder, omission of `LANDING_TARGET`, and command-only position tests documented as simulation shortcuts. Never interpret them as proved physical lateral alignment.
- **Full flight/cmd lifecycle, DEFER.** Refresh semantics, time-correlated observations, state-transition authorizations, command acknowledgments where available, target-loss recovery, and proper descent/landing gates.

Do not assign final migration-register IDs until these are reconciled against the user's canonical record to avoid duplicate identifiers.

## Refactor checkpoint: December xx, 20yy
