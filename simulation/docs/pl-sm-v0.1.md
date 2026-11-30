# AirByte PL State Machine: Provisional v0.1

Date: 2026-11-24. Status: DESIGN PROPOSAL, NOT IMPLEMENTED OR FLIGHT-VALIDATED.

## Purpose
Test the AirByte precision-landing state machine (sm) and state transitions (sts) before implementing cameras, marker rendering, and lidar in Gazebo Harmonic. Keep existing controller responsibilities (position alignment, orientation alignment, precision descent) while replacing input adapters incrementally.

## Explicit exclusions
- No automatic control of real hardware in v0.1. The flight adapter is either a mock or an explicitly SITL-only adapter.
- Scripted observations are not proof of physical convergence.
- No claim that camera, ArUco, lidar, or `LANDING_TARGET` integration is implemented.
- A successful mode-change/arm/takeoff request is not proof of vehicle response or touchdown.

## Observation contract
The sm consumes `TargetObservation` with:
- `source`: `scripted`, `gz_truth`, or eventually `aruco`.
- `stamp_sim_ns` and a monotonically increasing observation sequence number (new observations only).
- `marker_id`, `found`, `quality`, and validity/status fields.
- `error_x_m`, `error_y_m`: lateral target-relative error **in an explicitly documented frame**; direction conventions must be defined before live commands.
- `error_yaw_deg`: signed shortest-angle yaw error in [-180, 180]. The old detector's `pose.z` represents yaw in parts of the legacy code; it is **not** altitude.
- `range_m`: ground/target range, `range_valid`, `range_timestamp_ns`. May be injected for tests; this alone does not feed ArduPilot's built-in altitude estimator.

Other inputs: ArduPilot arm/mode/flying status; command acknowledgments; flight mode; operator go/abort; clock; fault signals.

## Proposed states
| State | Responsibility | Normal exit |
|---|---|---|
| `INACTIVE` | No automated movement; wait for authorized mission phase | `SEARCHING` |
| `SEARCHING` | Establish reliable target lock, verify identity and freshness | `POSITION_ALIGN` |
| `POSITION_ALIGN` | Request/maintain lateral alignment; check measured XY convergence | `ORIENTATION_ALIGN` |
| `ORIENTATION_ALIGN` | Command target yaw, then wait for a *new* post-command observation | `VERIFY_ALIGNMENT` |
| `VERIFY_ALIGNMENT` | Ensure both XY and yaw remain stable following yaw motion | `PRECISION_DESCENT` or `POSITION_ALIGN` |
| `PRECISION_DESCENT` | Request LAND with valid target stream when PL backend is enabled; monitor status | `VERIFY_LANDING` |
| `VERIFY_LANDING` | Independently verify touchdown and disarmed/not-flying status | `MISSION_END` |
| `HOLD` | Stop further autonomous transition commands, apply defined safe pre-descent policy, reacquire | `SEARCHING` or `ABORT` |
| `ABORT` | Explicit failure/manual takeover; record cause and inhibit further automated commands | terminal |
| `MISSION_END` | Record successful completion and shut down controls/logging cleanly | terminal |

## Guard rules (initial test placeholders, not flight-tuned)
- Search: 18 valid detections among 20 **new** scored observations with same marker ID.
- Accepted observation must be finite, use the expected marker ID, be within the allowed time age, and not be a duplicate sequence number.
- XY alignment: absolute errors below configurable tolerances, continuously for configurable dwell time, with fresh observations.
- Yaw alignment: shortest signed yaw error below tolerance, continuously for dwell time, using observations newer than the most recent yaw command.
- Verify both XY and yaw after yaw movement before descent; if XY drifts, return to position alignment.
- Descent requires operator authorization, appropriate vehicle state, reliable target stream, and validated backend/range inputs.
- Never use range alone to disarm; require authoritative ArduPilot landed/disarmed indications.
- If observations are lost before descent, halt further commands and follow a documented HOLD policy. During LAND, follow verified ArduPilot `PLND_STRICT` / target-loss behavior; do not blindly switch to LOITER or disarm.
- Separate simulation-time freshness from wall-clock deadlines and account for resets or pauses.

Provisional config examples for test scenarios: `search_window=20`, `min_found=18`, `max_age_s=0.3`, `xy_tolerance_m=0.15`, `yaw_tolerance_deg=5`, `dwell_s=0.75`. These are not endorsed thresholds for hardware.

## Input and actuator adapters
- `ScriptedObservationSource`: fixture events from JSON/CSV; used with `MockVehicleAdapter` for deterministic sm/sts unit tests.
- `GazeboTruthObservationSource`: obtain model pose and an explicitly configured *virtual* target pose, compute `T_body_target = inverse(T_world_body) @ T_world_target`, then convert to a documented error frame. This does not require a rendered marker or actual lidar.
- `ArucoObservationSource`: later subscribes to the ROS image stream, produces timed confidence-scored target-relative observations.
- `MockVehicleAdapter`: records requested modes, position/yaw commands, LAND, arming, and acknowledgments, never actuates the sim.
- `SitlVehicleAdapter`: only after tests pass and the connection is confirmed to be SITL. Maps to actual DDS commands and, where necessary, MAVROS 2 `landing_target`/MAVLink. Reject real-hardware endpoints by default.

## Existing controller intentions to preserve
- `POSITION_ALIGN`: legacy plan uses LOITER + Precision Loiter for lateral centering.
- `ORIENTATION_ALIGN`: legacy plan uses GUIDED + `MAV_CMD_CONDITION_YAW`.
- `PRECISION_DESCENT`: legacy plan uses LAND + continual MAVLink `LANDING_TARGET` measurements.
- Each mode change must be confirmed before its corresponding motion command; state transitions depend on *subsequent measured convergence*, not simply issuing a command.

## Milestones and tests
1. Unit: single-pulse acquisition (never authorize), 18/20 successes (authorize), wrong ID (reset/deny), duplicate frame (ignore), stale data (HOLD), yaw wraparound +/-180, XY regression after yaw (re-align), abort and touchdown checks.
2. Scripted integration: scenario runner produces dated state-transition trace with event, old state, new state, guard evaluation, command and ack; no Gazebo needed.
3. Gazebo truth loop: virtual marker pose, simulated aircraft moves; errors change as it moves; validate coordinate frames and convergence.
4. Perception: integrate virtual camera/ArUco plus downward lidar; compare against Gazebo ground truth.
5. PL: integrate `LANDING_TARGET`, ArduPilot PL params, target-loss strategy, and confirmed touchdown in SITL.

See `pl-sm-flow.mmd` for the editable state transition chart.
