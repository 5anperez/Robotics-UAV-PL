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

**NOTE THAT THEY HAVE NOW BEEN ROCONCILED SO GO AHEAD AND STANDARDIZE THEM! THEY SHOULD MAP TO IDS R-020–R-027**

## Refactor checkpoint: December 23, 2026

### Milestone: Command-level integration to reliable state-machine ownership

**Scope:** Physical⇔SITL counterpart migration planning; synthetic detector freeze semantics; landing and abort policy; post-command perception verification; controller-result standardization; later ROS 2 sensor adapters.

**Source artifacts reviewed:** `sitl_arucoDetector(8).py`, `sitl_testThreadPL(8).py`, `sitl_positionController(1).py`, `sitl_orientationController(1).py`. The new source versions are **not yet verified in a new Gazebo flight**; findings below are from code inspection and isolated detector/helper tests. The previous integrated SITL flight was reported successful at the command level.

## Migration register additions

The register below proposes IDs starting at `R-028` after prior draft entries `R-020`–`R-027`. **Reconcile against the master register before merging** to avoid reusing IDs.

| ID | Modification / discovery | Classification | Evidence or status | Physical-mission treatment |
| --- | --- | --- | --- | --- |
| R-028 | Single detection-statistics writer via `_record_detection()` | PORT | Two new variants inspected; alternate favored | Preserve OpenCV source; unify counting and publication with shared timestamp |
| R-029 | Separate statistics freeze from observation availability | PORT | Current variant can cause `read_observation()` timeout; reproduced locally | Add detector-local `freeze_stats()` independent of mission enum |
| R-030 | Correct SITL detector constructor after removal of unused `vehicle` | SITL-ONLY | `vehicle=` now raises `TypeError`; reproduced locally | Physical detector may still require vehicle for rangefinder/LANDING_TARGET; do not mechanically port |
| R-031 | Centralized LAND request + bounded disarm wait | PORT | Helper implemented; five mock tests pass | Verify ArduPilot landing evidence; no forced disarm from range alone |
| R-032 | Dedicated `ABORT_LAND` SM state | EVALUATE → PORT candidate | Pseudocode proposed, not flight-tested | Differentiate normal descent from recovery; one common landing helper |
| R-033 | Two-layer transition authorization: controller result + fresh pose | PORT | User started integrating; code has guard/transition bugs | Require current marker, freshness, thresholds and persistence |
| R-034 | Meaningful time provenance for command lifecycle | EVALUATE | Proposed design | Use monotonic app stamps and separate ROS sim/MAVLink clocks |
| R-035 | Controller result reduction + common `AlignmentStatus`/`AlignmentResult` | DEFER | Proposed | SM receives status/success/reason; controller-specific evidence logged |
| R-036 | Move `PLState` and transitions out of detector into SM owner | PORT | Six-phase migration plan | Vision must not own mission decisions; preserve compatibility during migration |
| R-037 | ROS 2 Gazebo camera and lidar adapter | SITL-ONLY implementation, PORT interface | Planned | Physical camera source shares observation interface; no simulated sensor in physical aircraft |
| R-038 | Explicit transient MAVLink listener cleanup via `try/finally` | PORT | Currently used in position controller | Keep callback lifetime bounded, remove even on exception |
| R-039 | RC override timeout vs low-throttle LOITER control-handoff hazard | HIGH-PRIORITY PORT | Reproduced in SITL Test A; mitigated in Test B's narrow scope | Finite timeout, keepalive, handoff and failsafe design required |
| R-040 | AP AUX 46 disabling clears existing RC overrides | EVALUATE | Confirmed through ArduPilot C++ source review | Pilot override recovery may itself expose low throttle; analyze before deployment |
| R-041 | Physical rangefinder vs SITL relative-home altitude | SITL-ONLY substitution | Current naive simulation has no range sensor | Do not confuse EKF relative height with ground clearance or landed state |
| R-042 | Avoid redundant `main()` disarm waits and unsafe finally paths | PORT | Current main waits but does not always command LAND | All abort paths request/verify landing before cleanup |
| R-043 | Correct tolerance labels/units and failed state handling | PORT | Current code uses orientation tolerance for X/Y and leaves false result unresolved | Separate `POSITION_TOLERANCE_CM` / `YAW_TOLERANCE_DEG`; explicit guard outcomes |

## 1. Detector hybrid options: reviewed decision

**Variant A (currently active):** `_publish_observation` holds the `Condition`, immediately returns if `_state == PLState.MISSION_END`, otherwise calls the original `_record_detection` and publishes an immutable snapshot.

**Variant B (commented alternative):** `_publish_observation` always publishes a fresh `ArucoObservation`; it calls `_record_detection(detected, now)` only while active. After MISSION_END, the statistics are held constant, but the producer still publishes sequence/timestamp updates until explicitly stopped.

**Decision: Variant B is preferable for the current architecture.** It prevents consumers waiting for newer observations from stalling during landing. It uses the *same* timestamp for count entry and observation publication. Keep `_record_detection` as the single statistics writer.

The actual detector's `Condition()` currently uses a default reentrant lock, so `_publish_observation()` may safely call `_record_detection()` while holding `self._condition`. For the longer-term implementation, introduce `_record_detection_locked(now, detected)` to avoid nested acquisitions and leave `_record_detection()` as a compatibility wrapper if required.

**Important semantic issue:** A `MISSION_END` transition currently happens immediately after LAND mode confirmation in the old main code, before automatic disarm. This is not ground contact. Decide whether statistics represent the full approach/landing or only acquisition/alignment. A `freeze_stats()` detector operation should be triggered by the selected evidence, not by a detector-owned PLState enum.

### The important engineering takeaway

**Freezing statistics and stopping observations are different policies.** The former protects measurement validity; the latter controls thread lifecycle. Combining them without considering `Condition.wait()` can make a correctly synchronized consumer time out. One immutable observation with a shared timestamp and statistics snapshot provides consistent evidence.

## 2. Mission completion, disarm acknowledgment and landed detection

The prior implementation called `vehicle.disarm(wait=True)` when LAND mode and relative-home altitude ≤ 0.5 m were observed. ArduPilot later reported an unsuccessful arm/disarm ACK followed by an actual disarm. DroneKit's wait means *the vehicle eventually reported not armed*; it does **not** attribute that state change to the specific request. The disarm could result from ArduPilot's landing detector, another operator command, or another permitted source. This is **observational completion, not command provenance**. The distinction does not make the state nondeterministic; it makes the check insufficient to attribute cause.

**Policy:** Do not issue a forced disarm at a lidar or EKF threshold. In normal LAND or ABORT_LAND, request LAND once, confirm mode, then wait with a bounded timeout for observed disarm. On timeout, log a critical failure and require an explicit recovery/escalation strategy rather than claim mission success.

### The important engineering takeaway

**Mode accepted ≠ landed ≠ disarmed ≠ disarm command acknowledged.** These are separate events. A reliable state machine preserves their order and does not infer touchdown from relative-home altitude or from one rangefinder sample.

## 3. Abort-path architecture

**Current bug:** The main script has a `POSITION_ALIGN` command success value and a new X/Y guard, but no `else` action on either failure. A subsequent iteration triggers the `position_attempted` exception. The orientation helper continues to set MISSION_END directly on failure, so no LAND request is sent. Top-level `finally` then waits for disarm without initiating recovery.

**Proposed state contract:**

```text
SEARCHING -> POSITION_ALIGN
POSITION_ALIGN -> ORIENTATION_ALIGN only if command + post-command X/Y authorized
POSITION_ALIGN -> ABORT_LAND for current test when command/pose guard fails
ORIENTATION_ALIGN -> PRECISION_DESCENT only if heading controller + fresh marker yaw authorized
ORIENTATION_ALIGN -> ABORT_LAND otherwise
PRECISION_DESCENT -> LAND request -> wait disarm -> MISSION_END
ABORT_LAND -> LAND request -> wait disarm -> MISSION_END
Any unexpected exception -> last-resort LAND attempt -> critical log if unavailable
```

Add only one enum member (`ABORT_LAND`) and use one shared helper for both landing paths. Retain existing `precision_landing()` and physical-counterpart structure. Remove the duplicated wait in `main()` once the landing operation owns the wait.

### The important engineering takeaway

**Every flight state must have a defined failure edge.** A terminal state should describe a confirmed result, not serve as an escape hatch from controller errors. A robust abort state preserves the distinction between completing the mission and recovering from an interrupted mission.

## 4. The meaning of alignment success

The reported integrated flight successfully validated position AUX activation/effective PWM and a vehicle-relative yaw command. However, the synthetic observation remained at x = 10.3 cm, y = 13.6 cm, yaw = −20° throughout. `PositionResult.INPUT_VERIFIED` is evidence of the RC command path, **not** lateral target convergence. `OrientationStatus.HEADING_VERIFIED` is evidence of vehicle-heading convergence, **not** marker-relative yaw convergence.

**Layer 1:** Controller confirms execution and its domain-specific telemetry (RC PWM, vehicle heading).  
**Layer 2:** SM evaluates a *new* valid marker observation after the command and verifies X/Y or yaw tolerance.  
**Layer 3 (later):** Sustain alignment for a dwell/measurement window, detect stale measurements/target loss, and authorize next state.

Use `POSITION_TOLERANCE_CM` and `YAW_TOLERANCE_DEG`. Current `POSITION_ALIGN` mistakenly compares X/Y with `ORIENTATION_TOLERANCE`, and does not transition when the guard fails. Synthetic X/Y = (10.3, 13.6) cm fails a ±5 cm per-axis test. To validate the full happy path, script a new synthetic observation satisfying tolerance, not a forced transition.

### The important engineering takeaway

**A controller reports what the vehicle or command channel did; the perception system reports what the target looks like now; the SM decides whether evidence warrants a transition.** None should silently impersonate another's authority.

## 5. Command lifecycle and timestamp verification

For every controller invocation, record a monotonic `command_started_at` and `command_completed_at`, plus the latest detector sequence before execution. Command-send time, confirmation time, and *post-command observation time* have different meanings.

Timestamps immediately help to (a) distinguish actual telemetry received after a command from old cached readings; (b) measure mode-transition and control-response latency; (c) bound timeouts; (d) correlate log files; and (e) prevent treating a detector sample from before command completion as post-command validation.

**Caution:** `time.monotonic()` on the Python host, ROS simulated `/clock`, Gazebo sensor stamps, and MAVLink `time_boot_ms` are different clock domains. Do not compare their numeric values without an explicit clock conversion/mapping. Incrementing detector sequence numbers establish *new publication*, but a fixed synthetic source may repeat old world-state values; publication freshness alone is not physical state freshness.

## 6. `try/finally` for temporary listeners and cleanup

The position controller registers an `RC_CHANNELS` listener before sending an override and removes it in `finally`. A `return matched.wait(...)` calculates the value, then Python runs `finally` **before** returning it. The `finally` also runs if an exception occurs in the try body. This prevents stale listeners from accumulating across position-controller attempts.

Example:

```python
vehicle.add_message_listener('RC_CHANNELS', listener)
try:
    vehicle.channels.overrides['7'] = 2000
    return matched.wait(timeout=3)
finally:
    vehicle.remove_message_listener('RC_CHANNELS', listener)
```

### The important engineering takeaway

**Cleanup is an invariant, not an afterthought.** `finally` protects callback and resource lifecycles under normal return and exceptions. It does *not* guarantee that a subsequent landing command reaches the autopilot or that a broken connection can be recovered; that must be handled as a separate operational failure.

## 7. Reading the actual ArduPilot C++ source matters

Inspection of ArduPilot's `RC_Channel::do_aux_function_rc_override_enable()` (function 46) and `RC_Channels::set_gcs_overrides_enabled(false)` showed that disabling RC overrides actively **clears existing override state**. It is not just a prohibition on future MAVLink override packets. This matters because clearing RC3 = 1500 while LOITER is active can restore an underlying low RC3 and induce descent.

The physical override-enable AUX channel also ignores an injected override for that same channel, protecting the switch's authority from the same RC_OVERRIDE path. This is a useful implementation-level safety property, but not a universal security boundary.

### The important engineering takeaway

**Public API labels describe intentions; source code defines the actual state transition.** A function labeled "disable overrides" clears existing commands in ArduPilot, so the autopilot's flight mode and fallback stick positions must be safe *before* that operation.

## 8. Reproduced LOITER throttle handoff hazard

In Test A (`RC_OVERRIDE_TIME = 3`), effective RC3/RC7 dropped from (1500, 2000) to (1000, 1000) around 3.10–3.38 seconds. The observed height moved from approximately 3.96 to 2.04 m before GUIDED recovered. In Test B (`RC_OVERRIDE_TIME = -1`), RC PWM remained at requested levels across 16 sampled observations and ending height was ~4.03 m. Stage 3 `RCI2.OMask` remains unverified.

**Decision:** Do not adopt an unlimited override timeout as a physical safety solution. It isolates the immediate timeout failure in SITL but increases stale-override persistence if the companion fails. The physical solution needs a bounded refresh/keepalive policy, handoff verification, explicit release, fallback handling, and tested operator/failsafe policy.

### The important engineering takeaway

**This was a reproduced control-handoff hazard, not merely a failed timeout test.** The simulator revealed a mission-relevant failure mechanism already observed in physical flight. A passing input-verification test should be paired with tests for what happens if those inputs disappear during LOITER.

## 9. What belongs in the SM result versus logs?

The SM generally needs: `success/status`, failure classification, and enough command timing to select recovery and post-command perception. It does **not** need all 17 RC samples, the diagnostic baseline fields, exact MAVLink status text, or heading-history details to choose a transition. Keep full evidence in structured logs or optional controller-specific diagnostic records.

Do not unify status enums by discarding meaning. A generic `AlignmentResult(status, reason, completed_at)` can coexist with optional `PositionEvidence` and `OrientationEvidence`. Preserve compatibility Boolean facades during staged migration, then change call sites gradually.

## 10. State ownership and simulated sensors

`PLState` and `get_PLState/set_PLState` are currently in `sitl_arucoDetector.py`, while transition decisions live in `sitl_testThreadPL.py`. This reversal of ownership couples the perception source to mission policy. Migrate it in small commits: introduce SM-owned state, change callers, replace detector `MISSION_END` freeze check with `freeze_stats()`, then retire detector state helpers. Keep the physical detector's camera/rangefinder/MAVLink functionality intact until independent physical regression testing.

When sensors are introduced, let Gazebo produce images/ranges through Gazebo Transport, bridge them into ROS 2 (`sensor_msgs/Image` and suitable range message), and let a perception adapter deliver the same `ArucoObservation` semantics to the mission. A perception node should own OpenCV; the SM should not need to know whether frames came from Gazebo or the real downward-facing camera.

## Next milestones / acceptance criteria

1. **Safety and recovery (immediate):** fix constructor mismatch and freeze semantics; `ABORT_LAND`, bounded LAND-to-disarm, exception recovery. Test success + position failure + yaw failure + mode timeout; all must request LAND or explicitly report unrecoverable loss of control.
2. **Controller standardization:** shared alignment status/result and minimal SM interface; separate diagnostic evidence and monotonic command timing. Preserve domain-specific verification.
3. **SITL lidar integration:** bridge simulated range sensor, validate height reference and touchdown confidence separately from ArduPilot disarm; avoid forced disarm from range alone.
4. **Camera/ArUco digital twin:** Gazebo ArUco world, image bridge, CameraInfo/optical frame, OpenCV perception node and observation topic; then real post-command marker convergence.
5. **Physical migration:** transfer approved PORT items incrementally; never equate passing SITL with flight safety.

**Checkpoint classification:** Command-level SITL integration previously passed; new freeze policy and abort-path refactor reviewed and pending integration; sensor-driven target convergence and physical flight acceptance remain deferred.

