# AirByte Precision Landing (Robotics-UAV-PL)

**Status:** Active development; simulation-first refactor of AirByte's autonomous precision-landing software.  
**Primary platforms:** ArduPilot ArduCopter SITL, Gazebo Harmonic, ROS 2 Humble, and the project's local DroneKit fork.  
**Last reviewed:** 2026-11-29.

## Purpose

Robotics-UAV-PL is the next iteration of AirByte Aviation's computer-vision-guided UAV precision-landing system. It separates the *behavior we want to test* (state transitions, control logic, and pose-error interpretation) from the *mechanism used to command a vehicle* (DroneKit/MAVLink today, with ROS 2 interfaces as appropriate).

The immediate goal is to develop and test against ArduPilot SITL in Gazebo before repeating experiments on the physical DJI F450 / Pixhawk 6C / Raspberry Pi 5 aircraft. The existing HeirDrop implementation is valuable reference material, not yet a production-ready specification of the new state machine.

## Local development layout

The repositories and workspaces are **siblings or neighbors, not nested dependencies**:

```text
~/airbyte/
├── ardu_gz_ws/                 # Existing ROS 2 + Gazebo + ArduPilot SITL workspace
├── ardu_ws/                    # Earlier ROS 2 / ArduPilot workspace; retained separately
└── dk/
    ├── dronekit-python/       # Locally modified DroneKit source
    ├── HeirDrop/              # Legacy flight / precision-landing implementation
    └── Robotics-UAV-PL/       # This repository
        ├── README.md
        └── sim/
            └── env/
                ├── README.md
                └── ardu_gz_ws.repos
```

This tree shows the *currently agreed locations and documentation paths*. Other source, test, and simulation directories will be added as the refactor progresses. Do not copy `ardu_gz_ws` or `dronekit-python` into this Git repository simply to make imports work.

## Architecture and boundaries

```text
Perception / pose estimates (future ROS 2 topic or local interface)
                            |
                         State machine
                            |
                +-----------+-----------+
                |                       |
       Position controller       Orientation controller
                |                       |
                +-----------+-----------+
                            |
                  Vehicle adapter (planned)
                            |
                  DroneKit / MAVLink
                            |
                      ArduPilot SITL
                            |
                     Gazebo Harmonic
```

- **Pure state-machine tests:** Test states, predicates, thresholds, and transitions without a running vehicle or a DroneKit import.
- **Vehicle-adapter / command tests:** Test actual connection, parameter reads, mode requests, RC overrides / auxiliary functions, yaw commands, and telemetry against SITL.
- **Integrated simulation tests:** Test real vehicle movement with ROS 2 / Gazebo, followed later by camera observations, target handling, and `LANDING_TARGET` integration.

ROS 2 DDS and MAVLink serve different roles. Do not assume every MAVLink command used by the legacy application already has an equivalent supported ROS 2 service. A DroneKit interface is an intentional near-term bridge, not an architecture violation.

## Command lifecycle (agreed design pattern; implementation pending)

A controller owns the lifecycle of each requested action:

1. **Issued:** A command or setting was transmitted.
2. **Accepted / acted upon:** Protocol evidence or relevant vehicle telemetry shows the command was processed. A `COMMAND_ACK` can help for commands that generate one; an ACK alone does not prove physical completion.
3. **Goal verified:** Independent telemetry (e.g. flight mode, heading error, position error, or RC/AUX status) meets a defined success criterion for an appropriate dwell time.

The state machine permits a transition only after receiving evidence of the required controller outcome. Timeouts and failures must be explicit. This contract is planned, **not yet implemented**.

## Getting started: current short path

Read [`sim/env/README.md`](sim/env/README.md) before changing the working simulation environment. For an initial DroneKit smoke test:

1. Launch the existing Gazebo / ArduPilot SITL scenario in the validated ROS 2 workspace:

   ```bash
   cd ~/airbyte/ardu_gz_ws
   source /opt/ros/humble/setup.bash
   export GZ_VERSION=harmonic
   source install/setup.bash
   ros2 launch ardupilot_gz_bringup iris_runway.launch.py
   ```

2. In **another terminal** using the Python interpreter intended for the DroneKit test, inspect the installation without reinstalling:

   ```bash
   python -m pip list --editable
   python -m pip show dronekit
   python -c 'import sys, dronekit; print(sys.executable); print(dronekit.__file__)'
   ```

3. If the local editable install is missing *in that interpreter*, install it there:

   ```bash
   python -m pip install -e ~/airbyte/dk/dronekit-python
   ```

4. Connect to a **free** MAVProxy output UDP port (historically `127.0.0.1:14550` and `127.0.0.1:14551`) and verify heartbeats / telemetry. Do not share one UDP listening port between competing client processes. See the environment guide for a minimal read-only script.

5. Test commands in isolation: mode reporting and changes, RC/AUX behavior, and `MAV_CMD_CONDITION_YAW` in **GUIDED**. Precision Loiter is a **LOITER-mode** function, not the yaw-controller command itself.

## Near-term test milestones

- [ ] Confirm Python interpreter and local editable DroneKit source path.
- [ ] Connect one DroneKit client to a dedicated SITL MAVLink output port and inspect telemetry.
- [ ] Read and, only if necessary, configure SITL's `RC7_OPTION` for Precision Loiter (`39`); check for duplicate AUX option assignments.
- [ ] Verify the difference between an RC channel override and actual activation of the associated auxiliary function. Clean up overrides on exit.
- [ ] Test Guided-mode `MAV_CMD_CONDITION_YAW`, with measured heading and wraparound-aware error rather than merely checking send success.
- [ ] Test Loiter/Precision-Loiter activation **without asserting target tracking** until simulated `LANDING_TARGET` observations exist.
- [ ] Implement the controller command lifecycle and adapter interface.
- [ ] Port state-machine logic carefully from the legacy test branch; treat the divergent live branch as design context rather than blindly merging it.

## Reference material and environment provenance

- Legacy project: `~/airbyte/dk/HeirDrop/`.
- Local DroneKit fork: `~/airbyte/dk/dronekit-python/`.
- Simulation source workspace: `~/airbyte/ardu_gz_ws/`.
- Environment validation, commands, caveats: [`sim/env/README.md`](sim/env/README.md).
- Exact source checkout manifest: [`sim/env/ardu_gz_ws.repos`](sim/env/ardu_gz_ws.repos). **Initially a placeholder**. Replace it with `vcs export --exact src` from the actual workspace before claiming reproducibility.
- [ArduPilot Guided-mode commands](https://ardupilot.org/dev/docs/copter-commands-in-guided-mode.html)
- [ArduPilot Precision Landing and Loiter](https://ardupilot.org/copter/docs/precision-landing-and-loiter.html)
- [Upstream ardupilot_gz](https://github.com/ArduPilot/ardupilot_gz)

## Safety and scope

Simulation success does not authorize copying a test sequence straight onto the real aircraft. RC overrides and flight-mode commands must be scoped to SITL during initial development, have explicit cleanup, and eventually include flight-state, arming, failsafe, and authority checks for real hardware. Do not use the historical live branch as a flight-ready reference without revalidation.
