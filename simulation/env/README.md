# AirByte ROS 2 / Gazebo / ArduPilot SITL Environment

**Last reviewed:** 2026-11-29  
**Role:** Reproducibility and validation notes for the external `~/airbyte/ardu_gz_ws` workspace.  
**Status:** Useful and experimentally validated; **not yet a complete clean-machine installation recipe**. The `ardu_gz_ws.repos` source-revision export is still pending.

## 1. What this document covers

This directory records the simulation *environment*, not the AirByte precision-landing application itself. It documents the versioned building blocks, launch/validation commands, known pitfalls, and the exact upstream repositories needed to reconstruct the workspace later. The source checkout manifest belongs in `ardu_gz_ws.repos`.

The living engineering/debugging journal can retain chronological reasoning and investigation. This file should remain a concise, actionable description of the environment and the evidence that it works.

## 2. Observed development setup

| Component | Known value / evidence |
| --- | --- |
| Host | Windows 11 with WSL2 |
| Linux | Ubuntu 22.04 |
| ROS 2 | Humble (`/opt/ros/humble`) |
| Gazebo | Harmonic, observed version 8.15.0 |
| ArduPilot | ArduCopter SITL from the source workspace; exact source revision **pending export** |
| Python | 3.10.12 observed |
| ROS 2 build tooling | `colcon`; `colcon-core` 0.21.3 observed |
| Main workspace | `~/airbyte/ardu_gz_ws` |
| Earlier separate workspace | `~/airbyte/ardu_ws` (keep distinct) |
| AirByte application repository | `~/airbyte/dk/Robotics-UAV-PL` |
| Local DroneKit source | `~/airbyte/dk/dronekit-python` |

These are *observations from prior sessions*, not claims that all system packages were frozen to exact versions. OS packages, pip packages, generated build artifacts, shell configuration, and any uncommitted source patches are **not** captured by a `.repos` file alone.

## 3. Known successful validation

### 3.1 Build and tests

- ArduPilot SITL package tests: **5/5 passed** in a prior test run.
- An ArduPilot DDS test run reported **23 passed**.
- The Gazebo integration package `ardupilot_gz_gazebo` initially failed `lint_cmake` because `CMakeLists.txt` contained trailing whitespace at **lines 21 and 71**. A later local run reported `No problems found` for that lint check.
- The matching upstream fix appears in [ArduPilot/ardupilot_gz PR #82](https://github.com/ArduPilot/ardupilot_gz/pull/82), which was **open and not merged** as of 2026-11-29. The PR also touches launch-file style issues. Do not assume the fix is on the upstream default branch.

One targeted test invocation previously used this *local compatibility workaround* for Python module resolution and lint tooling:

```bash
cd ~/airbyte/ardu_gz_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
env PYTHONPATH="/usr/lib/python3/dist-packages${PYTHONPATH:+:$PYTHONPATH}" \
    AMENT_CPPCHECK_ALLOW_SLOW_VERSIONS=1 \
    colcon test \
      --packages-select ardupilot_gazebo ardupilot_gz_gazebo \
      --executor sequential --parallel-workers 0 \
      --event-handlers console_direct+ \
      --return-code-on-test-failure
colcon test-result --all --verbose
```

**Important:** This command is recorded as a prior test procedure, not a claim that every possible package and test passes now. The `PYTHONPATH` prefix was a controlled workaround for differences between user-site and system-site Python packages. Do **not** add it permanently to `~/.bashrc` without proving that it is necessary.

### 3.2 Integrated simulation

The simulated system has previously run far enough to validate:

- ArduPilot SITL plus a micro-ROS/DDS agent, with ROS 2 `/ap/v1` interfaces and live telemetry.
- Pre-arm checks and **GUIDED** mode.
- Arm, command a roughly **2 m** takeoff, and issue **LAND**.
- Gazebo and ROS odometry values agreeing near **2.19 m** during the test.

**Remaining qualification:** The cited session did not conclusively document a final landed-and-disarmed outcome. That must be verified rather than inferred from the fact that a `LAND` request was sent.

A prior launch also exposed `sdformat_urdf` model-resource resolution problems involving `ardupilot_gazebo` models and the `gimbal_small_3d` resource. These affected robot-state publication / TF / RViz and should be rechecked whenever the simulation is rebuilt on a clean shell. The subsequent flight evidence confirms useful SITL integration, not necessarily that every visualization resource problem is permanently solved.

## 4. Launch the existing workspace

Terminal A:

```bash
cd ~/airbyte/ardu_gz_ws
source /opt/ros/humble/setup.bash
export GZ_VERSION=harmonic
source install/setup.bash
ros2 launch ardupilot_gz_bringup iris_runway.launch.py
```

Wait for SITL, MAVProxy, and the DDS agent to start. Inspect output for errors before attempting control. The earlier launch included MAVProxy configuration equivalent to:

```text
--master tcp:127.0.0.1:5760
--sitl 127.0.0.1:5501
--out 127.0.0.1:14550
--out 127.0.0.1:14551
```

These are **observed configuration values**; verify the active process arguments (`ps -ef | grep '[m]avproxy'`) each time the launch setup changes. MAVProxy `--out` means it sends telemetry to a listening client at that endpoint. Use a *dedicated* unused listening port per process, and add another MAVProxy output when needed rather than competing for the same one.

Terminal B, using the simulator ROS environment:

```bash
source /opt/ros/humble/setup.bash
source ~/airbyte/ardu_gz_ws/install/setup.bash
ros2 topic list | grep '^/ap'
ros2 service list | grep '^/ap'
```

The observed ROS 2 paths include `/ap/v1` services/topics, but the exact names/types should be discovered with `ros2 topic list -t` and `ros2 service list -t` from the active launch. Do not hardcode an assumed API based only on the path prefix.

## 5. Local DroneKit: verify before changing

DroneKit is intentionally external to the ROS 2 workspace and to the AirByte application repository.

In the intended **Python interpreter / virtual environment**:

```bash
python -c 'import sys; print(sys.executable)'
python -m pip list --editable
python -m pip show dronekit
python -c 'import dronekit; print(dronekit.__file__)'
```

Confirm the import resolves to `~/airbyte/dk/dronekit-python/dronekit/...` (the home prefix may expand to a different absolute path). Only if the editable installation is missing in that interpreter:

```bash
python -m pip install -e ~/airbyte/dk/dronekit-python
```

Editable installation is **per interpreter environment**, not per Git repository. Ordinary Python-source edits take effect on the next import (usually after a process restart). Packaging or dependency changes may require reinstalling.

### Initial read-only connection test

With SITL and MAVProxy running, save the following as a temporary local script, or execute it from an interactive Python shell. Use port `14551` only if it is not already claimed by another listener; `14550` is an alternative if free.

```python
from dronekit import connect

vehicle = connect("127.0.0.1:14551", wait_ready=False, heartbeat_timeout=30)
try:
    print("connected:", vehicle is not None)
    print("mode:", getattr(vehicle.mode, "name", None))
    print("armed:", vehicle.armed)
    print("global relative position:", vehicle.location.global_relative_frame)
    print("heading:", vehicle.heading)
finally:
    vehicle.close()
```

A successful Python import proves **packaging**. Successful DroneKit connection proves **transport/heartbeat**. Freshly changing mode/position/heading values and valid parameter reads strengthen evidence of **working telemetry**. These are different tests and should be logged separately.

If a connection hangs, confirm (1) SITL and MAVProxy are still alive, (2) the expected UDP output is configured, (3) no other process owns the port (`ss -lunp | grep -E '14550|14551'`), and (4) the installed DroneKit branch is the expected local one. Do not compensate by launching multiple simultaneous DroneKit connections to the same physical serial endpoint.

## 6. Safe order for controller-related SITL experiments

1. **Connection/telemetry only:** report mode, armed state, heading, position, and targeted relevant parameters.
2. **Mode transition:** request LOITER and separately observe that the reported mode changes. Mode assignment is not proof of success.
3. **Precision Loiter auxiliary behavior:** inspect `RC7_OPTION` first. Value `39` maps to Precision Loiter; the function acts in LOITER mode. Test **either** a carefully scoped RC7 override **or** `MAV_CMD_DO_AUX_FUNCTION` for function 39, recording what ArduPilot reports. Do not mistake a high RC input for proof of active precision target tracking. Clear overrides in a `finally` block.
4. **Yaw behavior as a separate experiment:** use **GUIDED** for `MAV_CMD_CONDITION_YAW`; capture actual heading before and after, check timeout and wrapped yaw error, and distinguish command acknowledgment from heading convergence.
5. **Visual feedback later:** do not test actual precision tracking / landing until simulated or real `LANDING_TARGET` messages are available and validated.

**Why two experiments?** Loiter + Precision Loiter and Guided-mode yaw are distinct operating contexts. One controller should not silently assume that a yaw command has the same effect after switching into LOITER. Likewise, selecting an auxiliary function and activating it are distinct actions; assigning `RC7_OPTION=39` alone does **not** turn Precision Loiter on.

For real flight hardware, revisit failsafes, RC authority, thresholds, and control-source isolation before reusing any procedure.

## 7. Reproducibility: export exact source checkouts

**Do this from the actual workspace only after checking its Git working trees.** The resulting file replaces the intentionally empty `ardu_gz_ws.repos` placeholder in this directory.

```bash
cd ~/airbyte/ardu_gz_ws
vcs status src
vcs export --exact src > ~/airbyte/dk/Robotics-UAV-PL/sim/env/ardu_gz_ws.repos
```

Inspect the resulting YAML before committing:

```bash
sed -n '1,160p' ~/airbyte/dk/Robotics-UAV-PL/sim/env/ardu_gz_ws.repos
```

`vcs export --exact` pins the checked-out repository commits. **It does not serialize uncommitted whitespace fixes, working-tree changes, package installations, or build artifacts.** To preserve local modifications separately, inspect `git status --short` within the affected repository and produce a patch if needed, for example:

```bash
cd ~/airbyte/ardu_gz_ws/src/ardupilot_gz
git status --short
git diff --binary > ~/airbyte/dk/Robotics-UAV-PL/sim/env/ardupilot_gz-local.patch
```

The above patch path is a **possible** destination, not a statement that a patch file already exists. Only create/commit that patch when needed and after inspecting it for unintended content.

For a future clean checkout, a recorded manifest can be imported with:

```bash
mkdir -p ~/airbyte/ardu_gz_ws/src
cd ~/airbyte/ardu_gz_ws
vcs import src < ~/airbyte/dk/Robotics-UAV-PL/sim/env/ardu_gz_ws.repos
```

Importing source commits alone is **not** a complete installation; OS libraries, ROS dependencies, Python packages, shell environment, local patches, and compilation must be restored and validated separately.

## 8. Tracked issues and non-destructive diagnostics

- **Old DDS test stalls:** Earlier `colcon test` sessions hung with pytest/SITL/socat processes still running. Use targeted tests, explicit timeouts when warranted, and inspect process trees rather than reinstalling the environment.
- **Python package precedence:** User-site NumPy and system NumPy versions differed in previous ROS tests; the working `PYTHONPATH` workaround was scoped to the command. Inspect `sys.path` and module paths before changing installations.
- **Gazebo model URIs:** For TF/RViz failures, review `GZ_SIM_RESOURCE_PATH`, `SDF_PATH`, model-package resolution, and the actual `sdformat_urdf` error messages. Do not assume setting a variable without inspecting its contents solves missing models.
- **AUX switch conflicts:** `AP: Arm: Duplicate Aux Switch Options` was seen previously. Inspect all `RCx_OPTION` assignments before configuring Precision Loiter; do not assign the same restricted function to multiple conflicting switches.
- **GUI vs simulator process:** WSLg rendering problems can be separate from healthy headless physics/SITL. Validate telemetry and Gazebo server operation independently of GUI appearance.

## 9. Next evidence to capture

- [ ] Replace the `.repos` placeholder with the **real exact revision export**.
- [ ] Record `git status` for any relevant locally patched repositories.
- [ ] Capture `python -m pip show dronekit` and `dronekit.__file__` for the interpreter used by the new test.
- [ ] Run and record the DroneKit read-only connection test on an unoccupied MAVProxy output port.
- [ ] Verify mode commands and Precision Loiter activation independently.
- [ ] Verify measured heading convergence for Guided-mode yaw.
- [ ] Document landing completion and disarm evidence from an integrated run.

This README is deliberately evidence-based. Update the known-good facts after each confirmed test rather than retroactively treating proposed commands as executed results.











# Environment reproducibility strategy

The repository is a *recipe and record*, NOT a complete copy of Ubuntu, WSL2, NVIDIA drivers, ROS 2, Gazebo, or ArduPilot.

Use `scripts/snapshot_workspace.sh` to record exact Git refs via vcstool, paths (especially `SDF_PATH` and `GZ_SIM_RESOURCE_PATH`), package versions and local `ardupilot_gz` patches. Inspect the outputs before commit. This does not capture untracked files or other upstream source modifications; check all repos with `vcs status src` and take additional patches as needed.

Restore on a clean machine by installing documented OS/ROS/Gazebo/driver versions, importing repository manifest via `vcs import src < simulation/env/ardu_gz_ws.repos`, replaying consciously reviewed local patches, resolving dependencies, building with `colcon`, exporting the known resource paths, then executing an Iris startup/flight smoke test.

Keep large logs, `.ova`/`.vmdk`, model downloads, build/install directories and sensitive credentials out of Git. Use backed-up disk/WSL exports when a bit-for-bit machine recovery is required. Git saves *source history*, not the entire machine state.































