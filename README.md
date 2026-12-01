# AirByte Precision Landing State Machine

**Specification:** v0.1  
**Status:** Proposed architecture  
**Environment:** ROS 2 Humble + Gazebo Harmonic + ArduPilot SITL  
**Initial approach:** Route 2, synthetic observations

## Objective

Develop a deterministic, testable State Machine that coordinates target acquisition, lateral positioning, yaw alignment, alignment verification, precision descent, and mission completion.

The State Machine must be independent of the perception mechanism producing its target observations.

Initial testing will use scripted pose errors and a mock vehicle adapter. Subsequent testing will integrate Gazebo-derived observations, real vehicle movement in SITL, and eventually camera-based ArUco detection.

The project's natural division:
- Legacy work: ROS 1, Gazebo Classic, original ArUco environments, models, and launch files.
- Current work: ROS 2 Humble, Gazebo Harmonic, ArduPilot SITL, controllers, State Machine, and tests.

## State definitions

| State | Purpose |
|---|---|
| `INACTIVE` | Wait for mission authorization. No automated movement. |
| `SEARCHING` | Acquire a reliable target observation and validate marker identity. |
| `POSITION_ALIGN` | Reduce lateral X/Y error using the position controller. |
| `ORIENTATION_ALIGN` | Reduce yaw error using the orientation controller. |
| `VERIFY_ALIGNMENT` | Confirm X/Y and yaw remain aligned after orientation changes. |
| `PRECISION_DESCENT` | Initiate and monitor ArduPilot precision descent. |
| `VERIFY_LANDING` | Verify touchdown and the disarmed/not-flying state. |
| `MISSION_END` | Record successful completion and terminate mission processing. |
| `HOLD` | Prevent further autonomous transitions when pre-descent observations become invalid. |
| `ABORT` | Stop automated mission processing and transfer control according to a defined safety policy. |

`INACTIVE` is the pre-mission state. `SEARCHING` is the first active PL state.

## Target observation interface

The State Machine consumes an observation containing:

- Observation timestamp and unique sequence number.
- Observation source: `scripted`, `gz_truth`, or `aruco`.
- Marker ID and detection status.
- X and Y target-relative position errors.
- Signed yaw error in degrees.
- Range/altitude measurement and validity.
- Detection quality and confidence information.

All quantities must have explicit units and coordinate-frame definitions.

The existing use of `pose.z` as yaw error will be replaced at the interface boundary by the explicit field `error_yaw_deg`. Altitude and range remain separate quantities.

## Transition rules

### SEARCHING → POSITION_ALIGN

Requires a fresh observation stream, correct marker identity, and sufficient detection reliability.

Provisional acquisition gate: 18 successful observations among 20 new observations.

### POSITION_ALIGN → ORIENTATION_ALIGN

Requires lateral X/Y errors within configurable tolerances and sustained stable alignment.

Issuing a position command does not satisfy this transition.

### ORIENTATION_ALIGN → VERIFY_ALIGNMENT

Requires yaw error within tolerance using new observations acquired after the yaw command.

### VERIFY_ALIGNMENT → PRECISION_DESCENT

Requires stable X/Y and yaw alignment, valid sensor information, appropriate vehicle mode and health, and authorization to descend.

If position alignment has degraded, transition back to `POSITION_ALIGN`.

### PRECISION_DESCENT → VERIFY_LANDING

Requires authoritative indications that the vehicle has landed. Distance alone is insufficient.

### VERIFY_LANDING → MISSION_END

Requires confirmation that the vehicle is no longer flying and is disarmed.

See the following flow charts for helpful visualizations of the 1. State Machine and 2. the state transitions in simulation/docs/pl-sm-flow-v0.2.png and simulation/docs/pl-sm-sts-flow-v0.1.png, respectively.

## Failure policies

Stale, missing, malformed, or mismatched observations must not authorize movement or state advancement.

Before descent, target loss leads to a defined HOLD/reacquisition policy.

During descent, target-loss handling must respect the configured ArduPilot PL behavior. The State Machine must not blindly change modes or disarm an airborne vehicle.

All autonomous actuator commands are disabled by default outside a verified SITL test environment.

## Initial test strategy

**Phase A:** Deterministic State Machine tests using scripted observations and a mock vehicle adapter.

**Phase B:** Closed-loop SITL tests using Gazebo vehicle pose and a virtual, fixed target pose.

**Phase C:** Replace Gazebo-derived observations with simulated ArUco observations.

**Phase D:** Integrate the downward-facing lidar and validate full ArduPilot precision descent.

## Acceptance criteria for v0.1

The first version is complete when it can reliably traverse the intended states using scripted inputs, reject invalid transitions, handle target loss, prevent stale-data advancement, verify post-yaw alignment, and produce a reproducible transition log.

No claim of physical positioning accuracy or precision-landing performance is made at this stage.













