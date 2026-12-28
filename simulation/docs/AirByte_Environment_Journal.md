# AirByte Robotics 🚁 Development Environment Journal

## Journal Start: November 15, 2026

### Python/NumPy dependency audit

#### Decision Checkpoint

**Project objective:** Continue bringing up ArduPilot SITL + ROS 2 Humble + Gazebo Harmonic in WSL2 Ubuntu 22.04 using the new `~/airbyte/ardu_gz_ws` workspace while preserving the working `~/airbyte/ardu_ws` baseline. This investigation is **paused intentionally** after identifying and isolating the immediate DDS test-collection problem.

#### Decision

**Keep user-site NumPy 2.2.6 for now.** Use `PYTHONNOUSERSITE=1` on the targeted DDS-test invocation rather than uninstalling NumPy. Rationale: disabling the user site has already been shown to restore a compatible NumPy/SciPy import; it changes no installed packages and is scoped to the test command. By contrast, removal would leave several installed user-site packages with unsatisfied declared NumPy requirements. The ROS/Gazebo integration is the immediate priority. A full dependency cleanup is deferred until simulation milestones are complete.

This decision is **about risk and development velocity**, not a claim that all DDS tests already pass in `ardu_gz_ws`.

#### Confirmed evidence and observations

1. **WSL Python and installation policy:** `/usr/bin/python3` is base Python 3.10.12 (`sys.prefix == sys.base_prefix == '/usr'`); the PEP 668 marker `/usr/lib/python3.10/EXTERNALLY-MANAGED` does not exist. Default `sysconfig` scheme is `posix_local`, with purelib/platlib `/usr/local/lib/python3.10/dist-packages`, scripts `/usr/local/bin`, data `/usr/local`. The current user lacks write access to the system-level library and script directories, so an ordinary non-root system-wide pip installation cannot write there. No pip config files or effective pip config entries were reported.
2. **pip is itself shadowed by a user installation:** normal `/usr/bin/python3 -m pip --version` selects pip 24.3.1 from `~/.local/lib/python3.10/site-packages`, while `PYTHONNOUSERSITE=1 /usr/bin/python3 -m pip --version` selects Ubuntu's pip 22.0.2 under `/usr/lib/python3/dist-packages`.
3. **NumPy/SciPy versions and origin:** user-site NumPy **2.2.6** at `~/.local/lib/python3.10/site-packages`; Ubuntu system NumPy **1.21.5** and SciPy **1.8.0** at `/usr/lib/python3/dist-packages`. With `PYTHONNOUSERSITE=1`, `from scipy.spatial.transform import Rotation` printed `Rotation import: PASS`.
4. **DDS failure:** initial `colcon test` in `ardu_gz_ws` had `ardupilot_msgs` **31/31 CTest entries passed**, `ardupilot_sitl` **5/5 CTest entries passed**, and `ardupilot_dds_tests` **pytest collection failed** (0 items collected, 1 error, exit code 2). Trigger: `test_geopose_msg_received.py` imports `scipy.spatial.transform.Rotation`, leading to `ValueError: numpy.dtype size changed, may indicate binary incompatibility. Expected 96 from C header, got 88 from PyObject`. SciPy warns that its supported NumPy range is `>=1.17.3,<1.25.0`, but detected 2.2.6. This is an import/collection failure, **not a failed DDS functional assertion**. Some CTest `cppcheck` jobs succeed while explicitly declining to run cppcheck 2.7 due to performance issues.
5. **Direct reverse-dependency metadata for user-site NumPy:** ContourPy 1.3.2 (`numpy>=1.23`), Matplotlib 3.10.9 (`numpy>=1.23`), MAVProxy 1.8.75 (`numpy`, no version floor), `opencv-python` 5.0.0.93 (`numpy>=2` for Python >=3.9), `quantized-mesh-tile` 0.7.0 (`numpy>=2.0.0`), and Shapely 2.1.2 (`numpy>=1.21`). The active requirements of **ContourPy, Matplotlib, OpenCV and quantized-mesh-tile** are not satisfied by Ubuntu's NumPy 1.21.5. Optional/inactive NumPy requirements also appear for Pythran's documentation extra and VTK's NumPy extra. These are metadata constraints; they do not alone prove which specific applications would fail at runtime.
6. **Unrelated `pip check` findings:** PyNaCl 1.5.0 reports missing `cffi`; `ament-black` 0.2.6 requires `black==21.12b0` and `uvloop==0.17.0`, while system installations show `black 21.10b0` and `uvloop 0.16.0`. These three dependency inconsistencies remain with `PYTHONNOUSERSITE=1`. Normal pip 24.3.1 also warns `PyNaCl 1.5.0 is not supported on this platform`; that extra warning disappears using system-site-only pip, probably reflecting different pip checks, but root cause is not established. PyNaCl's WHEEL metadata lists a `cp310-cp310-linux_x86_64` tag, so the warning alone does not prove the platform is unsupported.
7. **DroneKit venv:** `/home/sanperez313/airbyte/dk/venv`, `pyvenv.cfg` says `home=/usr/bin`, `include-system-site-packages=false`, Python 3.10.12. Its Python executable confirms `sys.prefix != sys.base_prefix`, and `import numpy` raises `ModuleNotFoundError`; no NumPy distribution metadata is visible there. This venv currently has **no NumPy available**; that may be acceptable if its applications don't need it.
8. **Likely installation timing:** NumPy 2.2.6's user-site `numpy-2.2.6.dist-info` directory has filesystem Birth timestamp **2026-11-03 04:34:11 -0500** and `RECORD` Birth timestamp **2026-11-03 04:34:12 -0500**. `INSTALLER` contains `pip`; `REQUESTED` is absent. The user recalls running `pip install --upgrade pymavlink MAVProxy --user` around Nov 3. This is strong **circumstantial** evidence of why NumPy 2.2.6 appeared, but does not prove it was pulled in by that exact command without pip history. Filesystem timestamps are not cryptographically reliable installation records.
9. **Prior baseline:** DDS tests had passed in the original `ardu_ws` with isolated system-compatible Python packages (15 DDS tests reported passed previously). New `ardu_gz_ws` DDS test result remains **pending** after applying the workaround.
10. **File layout concepts:** `/usr/lib/python3/dist-packages` is Debian/Ubuntu-managed distribution packages; `/usr/local/lib/python3.10/dist-packages` is the local-system administrator default; `~/.local/lib/python3.10/site-packages` is hidden per-user Python packages. Both `dist-packages` and `site-packages` can be searched by the same base interpreter. `/usr/share/numpy3/versions` is package-maintainer metadata for `dh_numpy3`, not an installation of hypothetical NumPy 3.

#### Important reasoning / resolved misconceptions

- Distinct **installation directories** do not imply distinct **runtime import environments**. ROS packages need not be installed to `~/.local` in order to import dependencies from it; this happened in the DDS collection failure. Removing NumPy from user-site should not directly erase files under `/opt/ros/humble` or `~/airbyte/ardu_gz_ws/install`, but it changes imports and may violate other Python packages' requirements.
- A directory under `~/.local` generally indicates an installation performed by pip or another user-level installer, either explicitly or as a transitive dependency. It does not establish which command or application caused it.
- Bash `~` expands at the beginning of an **unquoted** word, e.g. `~/airbyte/dk/venv/bin/python`; inside quotes (or escaped), `~` is literal. Use `"$HOME/airbyte/dk/venv/bin/python"` for a safely quoted absolute path.
- Duplicate copies of libraries across APT, per-user installations and venvs are normal; they can be necessary for version compatibility, but duplicate directories do not guarantee compatible imports.

#### Immediate next action: targeted DDS regression test

First, from the new workspace:

```bash
cd ~/airbyte/ardu_gz_ws
PYTHONNOUSERSITE=1 colcon test \
  --base-paths src/ardupilot \
  --packages-select ardupilot_dds_tests \
  --python-testing pytest \
  --executor sequential \
  --parallel-workers 0 \
  --event-handlers console_direct+ \
  --return-code-on-test-failure

colcon test-result --all --verbose
```

Check the package-specific stdout/stderr or `build/ardupilot_dds_tests/pytest.xml` if this still fails. For progress toward Gazebo, recheck the new integration workspace's repo/package inventory and proceed with `ros_gz`/ArduPilot-Gazebo integration. Do not imply that the initial DDS-only build has validated Gazebo integration.

#### Deferred backlog (do not block simulation milestone)

- Determine all venvs/projects that need NumPy 2.x; migrate their dependencies into project-specific venvs where practical.
- Revisit user-site package inventory, pip history and the Nov 3 install command before any cleanup.
- Resolve `PyNaCl/cffi`, `ament-black/black`, and `ament-black/uvloop` separately, with APT versus pip ownership checks.
- Revisit global pip policy/permissions, global FastDDS checks, ROS/Gazebo source-build compatibility, and WSLg GPU-display issues as warranted by integration tests.
- Only after simulation baseline works, consider uninstalling user-site NumPy 2.2.6 with a documented migration plan for OpenCV, ContourPy, Matplotlib and quantized-mesh-tile.

**Final checkpoint label:** `Python dependency audit: documented; user-site NumPy retained; targeted DDS test with PYTHONNOUSERSITE=1 next; Gazebo Harmonic bring-up remains priority.`

## Journal checkpoint: November 15, 2026

**New confirmed findings:** Python search order established. User-site NumPy takes precedence over system NumPy. PYTHONNOUSERSITE=1 removes the user-site directory from normal import resolution, including pymavlink and MAVProxy. Current DDS testing remains active beyond 100 minutes, with several failures and no MAVProxy process visible.

**Historical root cause recovered:** The previous prolonged hang involved unavailable supporting services, including a MAVProxy startup failure and stale SITL port conflict, followed by an unbounded DDS parameter-service wait.

**Current hypothesis:** The new workspace may be reproducing the same failure chain.

**Next action:** Inspect the interrupted run's traceback, then use the previously successful system-first PYTHONPATH workaround for a bounded DDS test.

We're no longer investigating NumPy installations generally. We have a specific, previously observed integration failure to test against, and a workaround that already succeeded in the older workspace.

**Interrupted DDS integration run:**

- Test collection succeeded with 23 items.
- Nine integration tests failed among eleven completed tests.
- Test execution continued for more than 100 minutes before interruption.
- The subsequent process check found no remaining matched simulation or test processes.
- No new NumPy incompatibility appeared in the reported test results.
- The PYTHONNOUSERSITE=1 workaround was confirmed to hide user-site MAVProxy and pymavlink.
- Next experiment: restore user-site visibility while prioritizing system NumPy, then execute one bounded integration test.

We have evidence of a common integration problem, but not yet enough to name its root cause. The next single-test experiment should be substantially more informative than another two-hour full-suite run.

## Journal checkpoint: November 16, 2026

### **Milestone: DDS integration failure mechanism confirmed**

| Investigation                          | Result                                          |
| -------------------------------------- | ----------------------------------------------- |
| Original SciPy/NumPy incompatibility   | Diagnosed                                       |
| `PYTHONNOUSERSITE=1`                   | Fixes SciPy import but hides pymavlink          |
| MAVProxy startup failure               | Confirmed by full pytest log                    |
| Repeated DDS message failures          | Observed following MAVProxy startup failures    |
| Parameter-service hang                 | Identified unbounded service-availability retry |
| System-first `PYTHONPATH` workaround   | NumPy, SciPy, and pymavlink imports verified    |
| Corrected DDS integration test         | Pending                                         |
| Software modifications required so far | None                                            |

The key engineering lesson is that **an environment workaround must preserve the entire application's dependency graph, not just the package that originally failed**.

`PYTHONNOUSERSITE=1` solved one problem but created another because it affected more than NumPy.

Our new approach is more selective:

```python
PYTHONPATH="/usr/lib/python3/dist-packages${PYTHONPATH:+:$PYTHONPATH}"
```

It prioritizes the compatible system packages while leaving user-site packages accessible. We've now verified that behavior experimentally.

There is still some general risk in prepending a system directory to the import path, but we have no reason to broaden the investigation unless the corrected tests reveal another incompatibility.

### **Final assessment**

**We're in a substantially better position now than before the full log was available.**

Previously, we had nine DDS failures and several competing explanations.

Now we have direct evidence of a specific startup failure occurring repeatedly across the tests, a clear explanation for the prolonged hang, and a successfully verified alternative Python environment configuration.

The next meaningful milestone is getting that single UDP battery-message test to pass. If it does, we'll have moved from diagnosing Python imports to validating actual ArduPilot-to-ROS 2 DDS communication.

That's the progress we need before returning to Gazebo Harmonic. 🔧

**The important engineering takeaway**
Executable discovery and Python module discovery are separate operations.

Finding an executable does not guarantee that the Python interpreter executing it can find that executable's dependencies.

Similarly, an imported module generally doesn't get its own independent global search path. It ordinarily participates in the interpreter's shared import environment, although submodule imports additionally use their parent package's path.

This distinction is especially important in ROS 2, where launch files start multiple independent Python processes. Each process receives its own interpreter state and constructs its own `sys.path`, influenced by its executable, environment variables, and Python startup configuration.

We now understand both why the original DDS tests failed and why our alternative `PYTHONPATH` configuration addresses that particular dependency-visibility issue.

The next step remains the bounded UDP battery-message test with the system-first `PYTHONPATH` workaround. No package changes are required.

**Milestone achieved: First successful DDS integration test in `ardu_gz_ws`.**

**The UDP battery-message integration test passed, and the log confirms successful communication between ArduPilot SITL, MAVProxy, the micro-ROS Agent, and the ROS 2 test subscriber.** 🎉

Confirmed observations:

- NumPy 1.21.5, SciPy 1.8.0, and user-site pymavlink are simultaneously accessible using the system-first `PYTHONPATH` workaround.
- MAVProxy successfully connected to ArduCopter.
- ArduPilot initialized DDS over UDP.
- The micro-ROS Agent established a session and created communication entities.
- The ROS 2 battery subscriber received repeated telemetry measurements.
- The selected test passed in 21.02 seconds.
- The stderr notification primarily reflected ROS 2 informational logging, not a test failure.

**Current status:** UDP battery telemetry validated. Serial transport and the remaining DDS integration tests await validation.

One particularly satisfying detail is that it was achieved **without uninstalling NumPy, rebuilding ROS 2, or modifying either workspace's packages**.

The dependency investigation has finally paid for itself. The next job is to establish that the rest of the communication pipeline works just as reliably. 🔧

### **AirByte ROS 2 / ArduPilot: Full Test Suite Results**

**All tests passed!** 🎉 The latest log confirms that the `ardu_gz_ws` workspace successfully completed its full ROS 2 test suite, including the previously failing DDS integration tests and the Cppcheck tests that had been skipped.

This is a major milestone in our transition toward Gazebo Harmonic simulation.

**Cppcheck override: Successful**
This confirms that enabling:

```bash
AMENT_CPPCHECK_ALLOW_SLOW_VERSIONS=1
```

allowed the checks to run instead of being bypassed by the Cppcheck version restriction.

Cppcheck reported no problems in the generated code it examined. This does not prove the entire ArduPilot C++ codebase is defect-free, but it completes the validation we intended for `ardupilot_msgs`.

**What fixed the previous failures?**

Our investigation identified two related but distinct Python dependency problems.

Initially, user-site NumPy 2.2.6 conflicted with system SciPy 1.8.0, preventing DDS test collection.

We first worked around that with:

```bash
PYTHONNOUSERSITE=1
```

However, that also hid user-site `pymavlink`, preventing MAVProxy from starting and causing DDS integration failures.

The successful solution was:

```bash
PYTHONPATH="/usr/lib/python3/dist-packages${PYTHONPATH:+:$PYTHONPATH}"
```

This prioritizes compatible system NumPy and SciPy while preserving access to user-site MAVProxy dependencies.

**The full successful test run now validates that workaround beyond the isolated import checks.**

No NumPy uninstallation or ROS package reinstallation was required.

**Milestone: Full ArduPilot ROS 2 test suite passed in `ardu_gz_ws`.**

Confirmed findings:

- All three tested ROS 2 packages completed successfully.
- DDS integration tests passed 23/23.
- Cppcheck executed successfully using the override.
- Final aggregate results: 554 tests, zero failures, zero errors, zero skips.
- Total execution time: approximately 4 minutes, 10 seconds.
- The system-first `PYTHONPATH` workaround is validated for the full test suite.
- The previous Python dependency and DDS startup problems no longer block these tests.

**What remains?**

We have validated the ROS 2 packages and the DDS integration tests. **We have not yet validated the complete Gazebo Harmonic simulation**, including the Gazebo server, ArduPilot Gazebo plugin, vehicle dynamics, and ROS 2 communication while the vehicle is running in Gazebo.

That is our next major milestone.

**My assessment:** We can consider the ROS 2 test-validation phase successfully completed and move forward with Gazebo Harmonic integration. No additional Python dependency cleanup is justified at this stage.

After the debugging detour, 554 passing tests with zero skips is a rather satisfying result. 🚁

### **Where we stand**

| Requirement                          | Our status          | Evidence                              |
| ------------------------------------ | ------------------- | ------------------------------------- |
| Ubuntu 22.04 / WSL2                  | Completed           | Existing development environment      |
| ROS 2 Humble                         | Completed           | ROS 2 tools and tests working         |
| Micro-XRCE-DDS-Gen                   | Completed           | Installation established              |
| micro-ROS Agent                      | Completed           | Successfully established DDS sessions |
| `ardupilot_msgs`                     | Built and tested    | 31/31 CTest entries passed            |
| `ardupilot_sitl`                     | Built and tested    | 5/5 CTest entries passed              |
| ArduCopter SITL executable           | **Already working** | Launched during DDS tests             |
| `ardupilot_dds_tests`                | Built and tested    | 23/23 passed                          |
| Launch standalone SITL through ROS 2 | **Next step**       | Not yet independently validated       |
| Integrate Gazebo Harmonic            | Upcoming            | Separate milestone                    |

**The current architecture:**

Here's how the components fit together:

```md
                   ROS 2 application layer
                ┌───────────────────────────┐
                │ ROS 2 CLI                 │
                │ Custom autonomy nodes     │
                │ Publishers / Subscribers  │
                │ Services                  │
                └─────────────┬─────────────┘
                              │
                         ROS 2 / DDS
                              │
                ┌─────────────▼─────────────┐
                │ micro-ROS Agent           │
                │ XRCE-DDS ↔ DDS bridge     │
                └─────────────┬─────────────┘
                              │
                         XRCE-DDS / UDP
                              │
                ┌─────────────▼─────────────┐
                │ ArduPilot SITL            │
                │ ArduCopter + AP_DDS       │
                │ Simulated vehicle         │
                └─────────────┬─────────────┘
                              │
                            MAVLink
                              │
                ┌─────────────▼─────────────┐
                │ MAVProxy                  │
                │ GCS / Vehicle interface   │
                └───────────────────────────┘
```

There are two independent communication paths:

- **ROS 2 path:** ArduPilot's DDS client communicates with the micro-ROS Agent using XRCE-DDS. The agent exposes DDS entities that ROS 2 applications can discover and use.
- **MAVLink path:** ArduPilot communicates with MAVProxy for telemetry, vehicle commands, parameter management, and traditional ground-station functionality.

MAVProxy does not need to translate DDS messages or act as a bridge between ROS 2 and ArduPilot.

The combined ROS 2 launch file starts and coordinates all three processes. This matches the architecture described in ArduPilot's documentation.&#x20;

### **Updated milestone sequence**

| Milestone                                   | Status    |
| ------------------------------------------- | --------- |
| Environment investigation and stabilization | Completed |
| ROS 2 / DDS dependency installation         | Completed |
| Build ArduPilot ROS 2 packages              | Completed |
| Full test suite: 554 passed, 0 skipped      | Completed |
| **Launch standalone SITL using ROS 2**      | **Next**  |
| Inspect live ROS graph and telemetry        | Next      |
| Build and integrate Gazebo Harmonic         | Upcoming  |
| Run autonomy applications in simulation     | Future    |

**My recommendation:** Start with the read-only package and launch-file checks in section 3. If they succeed, proceed directly to the standalone ROS 2 SITL launch in section 4. We shouldn't reinstall dependencies or rebuild functioning components without evidence that doing so is necessary.

This gives us a clean intermediate milestone between passing automated tests and tackling the more complicated Gazebo integration.

## Journal checkpoint: November 17, 2026

**Standalone SITL + ROS 2 launch validated.**

Milestone achieved: Standalone ArduPilot SITL + ROS 2 communication ✅
The ROS 2 launch worked. More importantly, I've independently verified communication with ArduPilot outside the automated test suite.

I can now mark the standalone ROS 2 SITL milestone complete. Live /ap discovery, interface enumeration, and geographic pose telemetry are confirmed.

**Next milestone:** Verify the Gazebo repository import and build ardupilot_gz_bringup.

**Completed:** Standalone ArduPilot SITL launch through ROS 2, /ap discovery, service/topic enumeration, and live geopose telemetry.

**Current task:** Import the five missing Gazebo integration repositories while preserving the existing ArduPilot and micro-ROS Agent checkouts.

**Next task:** Verify package discovery, inspect dependencies, and build through ardupilot_gz_bringup.

### **Gazebo repository import: Successful ✅**

#### **Updated engineering checkpoint 1**

| Milestone                                      | Status                         |
| ---------------------------------------------- | ------------------------------ |
| Standalone ArduPilot SITL + ROS 2              | Completed                      |
| DDS integration tests                          | 23/23 passed                   |
| Full ROS 2 suite                               | 554 tests, zero failures/skips |
| Import Gazebo repositories                     | Completed                      |
| Verify Gazebo package discovery                | Next verification              |
| Inspect OSRF APT configuration                 | Next                           |
| Configure Harmonic APT and rosdep dependencies | Pending                        |
| Build `ardupilot_gz_bringup`                   | Pending                        |
| Launch Gazebo Harmonic + ArduPilot + ROS 2     | Pending                        |

We're now transitioning from source-code preparation to Gazebo's binary dependencies. This is exactly where careful package inspection pays off, especially with the Humble/Harmonic combination. 🔧

#### **Gazebo Harmonic APT audit: Looking good ✅**

**The following results confirm that the OSRF APT repository is already configured and Gazebo Harmonic is installed.**

I've also successfully imported the Gazebo source repositories, and colcon can discover `ardupilot_gz_bringup`.

There is one detail worth checking before proceeding with `rosdep`: my package list includes `gazebo11`, but it has no version number. That does **not necessarily mean Gazebo Classic 11 is installed**.

#### **What the inspection confirms**

| Component                              | Evidence                                            | Assessment                      |
| -------------------------------------- | --------------------------------------------------- | ------------------------------- |
| Ubuntu 22.04.5 LTS                     | `jammy`                                             | Correct OS                      |
| OSRF APT source                        | `/etc/apt/sources.list.d/gazebo-stable.list`        | Configured                      |
| OSRF signing key file                  | `/usr/share/keyrings/pkgs-osrf-archive-keyring.gpg` | Present                         |
| Gazebo CLI                             | `/usr/bin/gz`                                       | Available                       |
| Gazebo Harmonic metapackage            | `gz-harmonic 1.0.0-1~jammy`                         | Installed                       |
| Gazebo Sim 8                           | `libgz-sim8 8.15.0-1~jammy`                         | Installed                       |
| Gazebo Sim development headers         | `libgz-sim8-dev 8.15.0-1~jammy`                     | Installed                       |
| Gazebo rendering and physics libraries | `libgz-rendering8`, `libgz-physics7`                | Installed                       |
| ROS 2 Gazebo source packages           | Discovered by colcon                                | Available for building          |
| `ardupilot_gz_bringup` source          | `package.xml` exists                                | Ready for dependency validation |

#### **Gazebo repository and binary installation verified**

| Milestone                            | Status                          |
| ------------------------------------ | ------------------------------- |
| ArduPilot SITL + ROS 2 communication | Completed                       |
| DDS integration tests                | 23/23 passed                    |
| Full ROS 2 test suite                | 554 checks, zero failures/skips |
| Gazebo source repository import      | Completed                       |
| `ardupilot_gz_bringup` discovery     | Completed                       |
| OSRF APT repository configuration    | Already present                 |
| Gazebo Harmonic binary installation  | Already present                 |
| Gazebo Classic coexistence check     | Pending                         |
| Gazebo-specific rosdep configuration | Next                            |
| Build `ardupilot_gz_bringup`         | Upcoming                        |

**My assessment:** The environment appears well prepared for the Gazebo integration build. I have no evidence requiring a reinstall, a replacement APT source, or removal of existing libraries.

After those checks, I can move to `rosdep` and the build without another detour through package archaeology. 🔧

#### **Current milestone assessment**

| Task                            | Status                             |
| ------------------------------- | ---------------------------------- |
| ROS 2 Humble and ArduPilot SITL | Complete                           |
| DDS integration tests           | 23/23 passed                       |
| Full ROS 2 test suite           | 554 checks, zero failures or skips |
| Import Gazebo repositories      | Complete                           |
| Discover Gazebo ROS 2 packages  | Complete                           |
| OSRF APT source configuration   | Present                            |
| Gazebo Harmonic installation    | Confirmed, Sim 8.15.0              |
| Gazebo Classic 11 conflict      | Ruled out                          |
| Legacy Ignition libraries       | Present, no demonstrated conflict  |
| OSRF signing-key validity       | Not yet verified                   |
| Gazebo-specific rosdep source   | **Missing, next action**           |
| ROS 2 / Gazebo dependencies     | Pending validation                 |
| Build `ardupilot_gz_bringup`    | Upcoming                           |
| Launch Gazebo with ArduPilot    | Upcoming                           |

#### **Engineering checkpoint**

Our environment audit now establishes that the existing Gazebo installation is reusable. We do not need to add a duplicate OSRF repository, install Harmonic again, or remove the older Ignition libraries.

**The next logical action is to install `00-gazebo.list`, update rosdep, and examine the simulated dependency installation.**

One remaining caution: do not interpret an old keyring timestamp as an expired signing key. I'll verify its validity directly rather than modifying a functioning package configuration on suspicion alone.

I'm getting closer to building the Gazebo integration. And, remarkably, I've managed to avoid reinstalling half of Ubuntu in the process. 🔧

**The dependency plan flow chart:**

```mermaid
flowchart TD
    A["APT update + signature verification"] --> B{"APT healthy?"}
    B -->|No| X["Investigate repository or signing error"]
    B -->|Yes| C["Install Gazebo rosdep source"]
    C --> D["rosdep update"]
    D --> E["rosdep check"]
    E --> F["rosdep install --simulate"]
    F --> G{"Dependencies resolve?"}
    G -->|No| Y["Inspect missing rosdep keys"]
    G -->|Yes| H{"Packages to install?"}
    H -->|No| L["Build ardupilot_gz_bringup"]
    H -->|Yes| I["APT dry run"]
    I --> J{"No incompatible changes?"}
    J -->|No| Z["Review transaction before installing"]
    J -->|Yes| K["Install dependencies"]
    K --> L
    L --> M["Run Gazebo integration tests"]
```

**Gazebo APT and dependency preparation:**

Confirmed:

- OSRF APT repository configured.
- OSRF GPG public key present, no expiration date displayed.
- Gazebo Harmonic 8.15.0 installed.
- Gazebo Classic 11 not installed.
- ROS 2 Gazebo source packages successfully imported.
- ardupilot_gz_bringup discoverable by colcon.
- GZ_VERSION=harmonic configured.
Pending:
- Current APT repository signature verification.
- Gazebo rosdep source installation.
- Dependency resolution and APT transaction review.
- Build and test the Gazebo integration.

I require both successful rosdep resolution and an acceptable APT transaction, not merely the absence of error messages.

If rosdep check reports all dependencies satisfied and the simulated install proposes nothing, I can proceed straight to the build. Otherwise, the installation plan deserves inspection first.

∴ the next objective is no longer getting ArduPilot and ROS 2 to communicate. I've proven that works. It's getting Gazebo Harmonic's simulation environment integrated without disturbing the working system. 🚁

## Journal checkpoint: November 18, 2026

### **Dependency audit: Steps 1–6 look satisfactory ✅**

#### **Results**

| Step                            | Result                                     | Assessment |
| ------------------------------- | ------------------------------------------ | ---------- |
| 1. `sudo apt update`            | All repositories refreshed, including OSRF | Passed     |
| 2. Download `00-gazebo.list`    | HTTP 200, file saved                       | Passed     |
| 3. Inspect source               | Correct Gazebo rosdep YAML reference       | Passed     |
| 4. `rosdep update`              | Gazebo YAML loaded, cache updated          | Passed     |
| 5. `rosdep check`               | 12 missing dependencies identified         | Expected   |
| 6a. `rosdep install --simulate` | Commands generated for all 12              | Passed     |
| 6b. `apt-get -s install`        | 28 new packages, zero removals or upgrades | Passed     |

The most important result is:

```bash
0 upgraded, 28 newly installed, 0 to remove and 307 not upgraded.
```

That tells us the APT resolver can satisfy the proposed installation **without replacing any currently installed packages**, according to the current package database.

The additional 16 packages are transitive dependencies of the 12 packages requested by rosdep.

Also, your `rosdep check` reporting missing dependencies is not a test failure. Identifying what's missing is precisely its job at this stage.

#### **Final go/no-go assessment**

| Concern                         | Assessment                                            |
| ------------------------------- | ----------------------------------------------------- |
| OSRF signing key                | Accepted during APT update                            |
| Gazebo repository               | Accessible                                            |
| Gazebo rosdep source            | Configured successfully                               |
| Missing dependencies            | Resolvable                                            |
| APT installation conflicts      | None reported                                         |
| Planned package removals        | None                                                  |
| Planned upgrades                | None                                                  |
| Ignition tools                  | Not evidence of Fortress simulator installation       |
| SDFormat 12                     | Older dependency, apparently unnecessary for Harmonic |
| SDFormat 14 development library | Verify installed                                      |
| Full system upgrade             | Not required for this build                           |
| Dependency narrowing            | Optional                                              |

**Verdict: Go, subject to the quick SDFormat 14 check.** ✅

We've now completed the Gazebo dependency-resolution investigation.

The most valuable finding is that the older SDFormat 12 dependency can arise from the ROS 2 Humble condition in `sdformat_urdf`, even when Harmonic is selected. Its CMake configuration selects SDFormat 14 for Harmonic builds.

We've also established that APT can resolve the full dependency set without uninstalling or upgrading existing packages. The 307 pending system upgrades are a separate maintenance concern.

**Next milestone:** Install the resolved dependencies, build `ardupilot_gz_bringup`, and validate the Gazebo integration.

At this point, the package manager has given us a clean installation plan. We can finally return to building the simulator rather than investigating how many historical generations of Gazebo are hiding in Ubuntu's dependency graph. 🔧

#### **Your Gazebo Harmonic dependencies are correct ✅**

### **Updated engineering checkpoint 2**

| Milestone                             | Status           |
| ------------------------------------- | ---------------- |
| Gazebo Harmonic libraries             | Verified         |
| Gazebo rosdep configuration           | Completed        |
| External dependencies installed       | Completed        |
| `rosdep check`                        | All satisfied    |
| Build `ardupilot_gz_bringup`          | Ready to execute |
| Launch Gazebo Harmonic with ArduPilot | Next             |

Our next goal is to get `ardupilot_gz_bringup` and its dependencies successfully built. Once that succeeds, we'll be ready to inspect the Gazebo launch configuration and finally bring the simulated vehicle into the Gazebo environment. 🚁

**Possible patch and git contribution detected!**
There's a small naming discrepancy to watch out for: the guide uses `ardupilot_gz_applications`, but your previously confirmed package-discovery output lists `ardupilot_gz_application` (singular). Therefore, this is a genuine typo in ArduPilot's published instructions, and it can possibly be my first git contribution! I verified this against three independent pieces of evidence:

Evidence A: The published documentation (the official AP wiki 'ROS2 with Gazebo' guide)
Evidence B: The documentation source (the ArduPilot documentation repository)
Evidence C: The actual package (the upstream Gazebo repository)

Even my own colcon list output independently confirmed this. This is a legitimate documentation defect worth contributing upstream.

We should use the package name that actually exists in your workspace.

### **Gazebo Harmonic build: build succeeded ✅**

#### **Engineering assessment and recommendation**

| Finding                                            | Severity                 | Action                           |
| -------------------------------------------------- | ------------------------ | -------------------------------- |
| 13 packages built successfully                     | Success                  | Proceed                          |
| Harmonic libraries correctly selected              | Success                  | No action                        |
| ArduPilot Gazebo plugins compiled and installed    | Success                  | Verify through testing           |
| PC-Lint executable missing                         | Low                      | Document; no installation needed |
| Five deprecated SDFormat method warnings           | Low                      | Document; run conversion tests   |
| Unexplained `ardupilot_gazebo` stderr notification | Undetermined, likely low | Inspect `stderr.log`             |
| Runtime Gazebo functionality                       | Not yet validated        | Test, then launch simulation     |

We have successfully moved through dependency resolution and compilation. The next appropriate engineering activity is **verification through automated tests**, followed by the first full Gazebo simulation launch.

**Milestone: ArduPilot ROS 2 Gazebo integration build completed.**

Confirmed findings:

- 13 packages built successfully in 3 minutes, 39 seconds.
- ArduPilot Gazebo integration plugins compiled and installed.
- Gazebo Harmonic and SDFormat 14 were correctly selected.
- CMake detected missing PC-Lint and omitted that test.
- Five compiler warnings identified from deprecated SDFormat 14 APIs.
- No compilation or linking failures found in the three attached logs.

**Next:** Inspect separate stderr files, execute the focused tests, then proceed with the full Gazebo integration test suite.

We're now at the point where testing matters more than troubleshooting the installation. And that's progress worth keeping in the journal. 🔧

| Finding                                   | Status                                  |
| ----------------------------------------- | --------------------------------------- |
| Gazebo integration build                  | 13 packages successful                  |
| Three stderr notifications                | Fully explained                         |
| Harmonic and SDFormat 14 compatibility    | Build confirmed                         |
| Additional colcon underlay warning        | Identified, no demonstrated failure     |
| `sdformat_urdf` unit tests                | Compiled, execution pending             |
| ArduPilot documentation package-name typo | Confirmed upstream                      |
| First open-source PR                      | Planned for after simulation validation |
| Gazebo automated tests                    | Next milestone                          |

**My recommendation:** Run the three focused package tests next. We have enough evidence to proceed without modifying the working environment.

And I'm genuinely enthusiastic about the documentation contribution. It's small, but it's exactly how useful open-source contributions begin: someone follows the instructions, discovers that reality and documentation disagree, verifies the discrepancy, and submits a fix. The glamorous world of software engineering occasionally rewards being meticulous. 🚁

**Milestone: First Gazebo integration unit-test failure identified and isolated.**

Confirmed:

- `sdformat_urdf`: 13 CTest entries executed, 12 passed, one failed.
- Seven Google Test executables contained 52 individual cases: 49 passed, one failed, two skipped.
- The failure is `Joint.joint_revolute_default_limits`.
- Expected joint limits were ±1e16; actual values were ±infinity.
- All six registered code-quality checks passed.
- The SDFormat specification changed its default joint limits from finite values to infinity in version 1.10.

**Working hypothesis:** The test expectation is outdated relative to the SDFormat version used by Gazebo Harmonic.

**Next actions:** Inspect the local test fixture and converter implementation, then execute the remaining two Gazebo package tests.

This is exactly the kind of discrepancy that comprehensive testing is intended to uncover. We don't have a general integration failure; we have a reproducible assertion mismatch with a plausible explanation grounded in the upstream specification.

**Proceed with the two remaining package tests.** In parallel, retain the `sdformat_urdf` failure as an unresolved issue until we've verified the fixture and conversion semantics.

And there's potentially another opportunity here: if the failure really comes from outdated upstream test expectations, it could eventually become a separate open-source contribution to `ros/sdformat_urdf`. Unlike the ArduPilot documentation typo, that contribution would require a little more investigation and a carefully justified test change.

Your results narrow the investigation considerably. **The failing joint-limit test appears to be checking outdated SDFormat defaults, while the conversion code is faithfully copying the values returned by SDFormat 14.** That's a stronger diagnosis than we had previously.

#### **Updated engineering assessment**

| Finding                                              | Status            |
| ---------------------------------------------------- | ----------------- |
| SDFormat conversion copies the parser's limit values | Confirmed         |
| Joint-limit test expects ±1e16                       | Confirmed         |
| Actual converted limits are ±infinity                | Confirmed         |
| Specification changed defaults in SDF 1.10           | Confirmed         |
| Local test fixture's SDF version and limits          | Not yet inspected |
| `ardupilot_gazebo` CTest tests                       | None registered   |
| `ardupilot_gz_gazebo` CTest tests                    | Five registered   |
| Actual Gazebo plugin runtime behavior                | Not yet tested    |

My recommendation is to **leave the SDFormat source unchanged**, complete the five Gazebo checks, and then proceed toward a runtime integration test while retaining the joint-limit failure as an unresolved test issue.

Once we inspect the fixture, we'll be able to distinguish a stale test expectation from a parser-version compatibility problem with substantially greater confidence.

And there's a useful engineering lesson here: a successful compilation proves that code can be built, static checks identify certain quality problems, unit tests verify individual behaviors, and integration tests verify components working together. We need all of those perspectives before declaring the ArduPilot/Gazebo environment operational. 🚁

### **Gazebo test results: Two distinct issues identified 🔍**

We should distinguish these milestones:

| Milestone                                       | Status                     |
| ----------------------------------------------- | -------------------------- |
| Gazebo Harmonic libraries installed             | Confirmed                  |
| 13 ROS/Gazebo packages built                    | Passed                     |
| `ardupilot_gazebo` tests                        | None registered            |
| `ardupilot_gz_gazebo` tests                     | 4/5 passed                 |
| `sdformat_urdf` tests                           | 12/13 CTest entries passed |
| Joint-limit compatibility issue                 | Open                       |
| CMake trailing-whitespace issue                 | Open, straightforward fix  |
| Gazebo plugin execution                         | Not yet tested             |
| Complete ArduPilot + Gazebo + ROS 2 integration | Not yet validated          |

**Recommended next steps** I would first correct the two trailing-whitespace violations and rerun the affected lint check. That removes a trivial failure from the test results without touching the simulation logic.

Then we can continue with broader integration testing while tracking the SDFormat compatibility question separately.

I would **not** reinstall packages, update ArduPilot, or change SDFormat's joint-limit implementation in response to these failures.

We've identified two distinct test failures:

- `ardupilot_gz_gazebo`**:** CMake formatting violations on lines 21 and 71. No evidence of a functional defect.
- `sdformat_urdf`**:** SDF 1.7 fixture produces infinite joint limits under SDFormat 14, contrary to the finite values expected by its test. Root cause requires further investigation.

The remaining tests passed, including Cppcheck and Cpplint for `ardupilot_gz_gazebo`.

**Overall assessment:** The environment remains suitable for continued integration testing. The new failure is limited to source formatting, while the older SDFormat issue deserves a more careful compatibility investigation.

We may have found ourselves two legitimate open-source contributions along the way. Apparently following the documentation and actually running the tests is a surprisingly effective way to discover what needs fixing. 🔧

**Your correction is exactly what we wanted.** ✅ The Git diff confirms you removed the two trailing-whitespace violations without changing the CMake logic, and the previously failing test now passes.

**Regenerated command: Run the five Gazebo checks** The five checks belong to `ardupilot_gz_gazebo`. We can rerun that package along with `ardupilot_gazebo`, as we did previously.

From the workspace:

```bash
cd ~/airbyte/ardu_gz_ws

source /opt/ros/humble/setup.bash
source install/setup.bash

export GZ_VERSION=harmonic
```

Then execute:

```bash
env \
    PYTHONPATH="/usr/lib/python3/dist-packages${PYTHONPATH:+:$PYTHONPATH}" \
    AMENT_CPPCHECK_ALLOW_SLOW_VERSIONS=1 \
    colcon test \
        --packages-select \
            ardupilot_gazebo \
            ardupilot_gz_gazebo \
        --executor sequential \
        --parallel-workers 0 \
        --event-handlers console_direct+ \
        --return-code-on-test-failure
```

#### **Where we stand 2**

| Milestone                                     | Status                           |
| --------------------------------------------- | -------------------------------- |
| ArduPilot/Gazebo compilation                  | Passed                           |
| Gazebo Harmonic dependencies                  | Verified                         |
| `ardupilot_gazebo`                            | Built; no CTest tests registered |
| `ardupilot_gz_gazebo` CMake formatting defect | **Corrected locally**            |
| Isolated CMake lint test                      | **Passed**                       |
| Complete five-check rerun                     | Next                             |
| `sdformat_urdf` joint-limit discrepancy       | Unresolved, documented           |
| Runtime SITL + Gazebo integration             | Pending                          |
| Upstream GitHub contribution                  | Planned                          |

**Milestone: First locally resolved upstream source-quality issue.**

We identified two trailing-whitespace violations in `ardupilot_gz_gazebo/CMakeLists.txt`, at lines 21 and 71.

The working tree was initially clean. After removing the whitespace, `git diff --check` reported no problems, and the previously failing CMake lint test passed.

The modification remains local and uncommitted. It is a candidate for a small upstream pull request after validating the complete test suite.

Our next step is straightforward: **rerun the five Gazebo checks and confirm the package now passes cleanly.**

And the GitHub contribution is becoming more tangible. We have an actual two-line patch, a reproducible failing test, and a passing result after the correction. That's a much better contribution than submitting something just because a linter looked offended. 🔧

**Your five Gazebo code-quality checks now pass, and we're ready to expand testing toward the SITL/Gazebo integration.** ✅

**Milestone: Gazebo package code-quality checks passed.**

Confirmed:

- `ardupilot_gz_gazebo`: all five registered CTest checks pass.
- CMake formatting issue corrected locally.
- `colcon test-result` for that package reports 19 recorded checks with zero errors, failures, or skips.
- ArduPilot/Gazebo integration packages previously compiled successfully.
- `sdformat_urdf` retains a separate, reproducible joint-limit test failure.
- Full SITL/Gazebo runtime integration remains unverified.

**Next milestone:** Complete the remaining selected package tests, then launch the Iris simulation.

We're close to the part where the simulated drone actually has to fly, rather than merely convince a series of compilers and linters that it deserves to exist. 🚁

### **ArduPilot/Gazebo test analysis: Two new failures identified 🔍**

I've examined your attached terminal output, including the individual test results and the aggregated `colcon test-result` report.

**The good news is that all 23 DDS tests passed, and the Gazebo packages we previously corrected are still passing.** The new failures are isolated to the `ardupilot_gz_bringup` package.

Even better, **we don't need additional test logs to identify these failures**. Your terminal output already contains the exact file locations, error codes, and reasons.

**Milestone: Broader ROS 2/Gazebo test suite completed; two new lint failures isolated.**

| Component                       | Current status            |
| ------------------------------- | ------------------------- |
| ArduPilot SITL package checks   | Passed                    |
| ArduPilot DDS integration tests | 23/23 passed              |
| Gazebo application checks       | 3/3 passed                |
| Gazebo description checks       | 3/3 passed                |
| Gazebo plugin package checks    | 5/5 passed                |
| Gazebo bringup checks           | 3/5 passed                |
| SDFormat-to-URDF tests          | Known joint-limit failure |
| Full Gazebo runtime validation  | Pending                   |

**Assessment:** We've identified 18 new formatting and documentation-style violations, but no new demonstrated functional defects.

I would correct these lint issues before rerunning the broader test suite, since we now know exactly where they are.

The next important engineering milestone remains launching the Iris simulation and verifying that Gazebo, ArduPilot SITL, and ROS 2 communicate correctly.

And we've uncovered a potentially worthwhile second contribution to `ardupilot_gz`: cleaning up its launch-file lint failures. I'd keep that as a separate pull request from the earlier CMake whitespace correction, or combine them into one focused code-quality PR if the maintainers prefer.

No dependency reinstallations, source-tree upgrades, or environment changes are justified by these findings.

**Correction: Our next milestone is launching the simulated drone and validating the complete ArduPilot + Gazebo Harmonic + ROS 2 system at runtime.**

We will postpone the remaining lint failures since we've established that they concern formatting and documentation conventions, not demonstrated defects in the simulation logic.

We can preserve them in our open-source contribution backlog without allowing them to delay the larger AirByte robotics project.

### **Full Gazebo runtime validation**

There is an important distinction between **successfully launching the simulation** and **validating that the simulation works correctly**.

The first is an action. The second is an engineering milestone.

Our validation will progress through several levels:

| Level              | Objective                  | Success criteria                                   |
| ------------------ | -------------------------- | -------------------------------------------------- |
| 1. Launch          | Start the simulation       | ROS 2 launch system starts the expected processes  |
| 2. Gazebo          | Verify physics simulation  | Gazebo server loads the world and Iris vehicle     |
| 3. ArduPilot SITL  | Verify flight controller   | SITL initializes and connects to the Gazebo plugin |
| 4. ROS 2 / DDS     | Verify communication       | ROS 2 discovers live ArduPilot topics and services |
| 5. Vehicle control | Verify simulated flight    | Vehicle can arm, take off, and respond to commands |
| 6. Stability       | Verify sustained operation | Simulation and communications remain operational   |

Only after these checks can we confidently say that our Gazebo integration is functional.

**Open-source contribution backlog** We'll preserve the following findings for later work.

| Repository                 | Issue                                                  | Status                              |
| -------------------------- | ------------------------------------------------------ | ----------------------------------- |
| `ArduPilot/ardupilot_wiki` | Incorrect `ardupilot_gz_applications` package name     | Verified, proposed documentation PR |
| `ArduPilot/ardupilot_gz`   | Two trailing-whitespace violations in `CMakeLists.txt` | Fixed locally, tests passing        |
| `ArduPilot/ardupilot_gz`   | Two Flake8 E501 violations                             | Documented                          |
| `ArduPilot/ardupilot_gz`   | Sixteen PEP 257 docstring violations                   | Documented                          |
| `ros/sdformat_urdf`        | Legacy SDF 1.7 joint-limit test fails with SDFormat 14 | Requires further investigation      |

The SDFormat problem is separate from the source-formatting issues. It remains a genuine test assertion failure, so we'll continue tracking it rather than classifying it as a harmless linter complaint.

When we're ready to contribute, we'll organize the changes into focused commits and pull requests against their respective upstream repositories.

**Milestone completed: Initial build and automated-test investigation.**

Confirmed:

- ArduPilot/Gazebo workspace successfully compiled.
- Gazebo integration package checks passed after the local formatting correction.
- All 23 ArduPilot DDS tests passed.
- Remaining Gazebo bringup failures are limited to Flake8 and PEP 257 checks.
- The SDFormat joint-limit discrepancy remains unresolved.
- No runtime Gazebo integration test has yet been completed.

**New milestone: Launch and validate the Iris quadcopter in Gazebo Harmonic.**

### **🚁 First Gazebo launch: What worked, and why the drone is missing**

**We've made real progress. Gazebo Harmonic's server and GUI launched, ArduCopter SITL started, and ROS 2 discovered the Gazebo bridge.** This is our first successful multi-component runtime startup.

However, the evidence points to a problem in the **robot visualization and TF pipeline**, and we still need to confirm that ArduCopter is actually exchanging simulation data with Gazebo.

One finding stands out immediately:

`robot_state_publisher` **is missing from your ROS 2 node list.**

That's important because the ArduPilot launch configuration normally starts this node to publish the robot's coordinate-frame relationships.

#### **What the results confirm**

| Component                   | Evidence                                | Assessment                              |
| --------------------------- | --------------------------------------- | --------------------------------------- |
| Gazebo Harmonic server      | `gz sim -v4 -s -r`                      | Running                                 |
| Gazebo GUI                  | `gz sim -v4 -g`                         | Running and rendering                   |
| ArduCopter SITL             | `arducopter --model json`               | Process running                         |
| micro-ROS agent             | UDP port 2019                           | Process running                         |
| Gazebo model                | `/model/iris/pose` and related topics   | Iris appears to exist in the simulation |
| ROS–Gazebo bridge           | `/ros_gz_bridge`                        | Node discovered                         |
| TF relay                    | `/relay`                                | Node discovered                         |
| RViz                        | `/rviz`                                 | Node discovered                         |
| Robot state publisher       | Absent from node list                   | **Needs investigation**                 |
| ArduPilot DDS communication | No unambiguous vehicle DDS topics shown | Not yet verified                        |

**Our immediate troubleshooting sequence**
In this order:

1. Verify Iris exists and retrieve its pose using `gz model`.
2. Confirm whether `robot_state_publisher` exists.
3. Inspect `/gz/tf`, `/tf`, and `/tf_static`.
4. Inspect the launch terminal for robot-description parsing errors.
5. Verify that the ArduPilot DDS topics or services are present.

**Keep the simulation running while collecting these observations.** None of these checks requires modifying your source code, rebuilding the workspace, or changing installed dependencies.

**Milestone: First Gazebo Harmonic GUI launch achieved.**

| Component                | Status                                                |
| ------------------------ | ----------------------------------------------------- |
| Gazebo server            | Running                                               |
| Gazebo GUI               | Rendering successfully                                |
| RViz GUI                 | Rendering, TF warning                                 |
| Iris model               | Gazebo topics discovered; visual confirmation pending |
| ArduCopter SITL          | Process running; simulation connection unverified     |
| micro-ROS agent          | Process running; DDS session unverified               |
| ROS–Gazebo bridge        | Node discovered                                       |
| `robot_state_publisher`  | Missing from node list                                |
| Full runtime integration | In progress                                           |

**Most important finding:** The graphics windows are opening, including Gazebo under WSL2.

Our immediate focus is no longer installing software. It's tracing the connections between the already-running components.

#### **We found the primary problem: The Iris model cannot be loaded 🚁**

Your latest diagnostics establish something we couldn't confirm before:

**Gazebo is running, but the Iris model was never successfully spawned. The strongest evidence points to a model-resource resolution failure in `sdformat_urdf`, which causes `robot_state_publisher` to crash.**

This also explains why RViz is complaining about missing transforms.

The encouraging part is that we have a specific failure to investigate, rather than an unexplained rendering problem. And importantly, your Gazebo GUI is now working under WSL2.

##### **Step A: Inspect the environment**

From a WSL terminal:

```bash
cd ~/airbyte/ardu_gz_ws

source /opt/ros/humble/setup.bash
source install/setup.bash

echo "GZ_SIM_RESOURCE_PATH=$GZ_SIM_RESOURCE_PATH"
echo "SDF_PATH=$SDF_PATH"
```

Then print the Gazebo resource paths separately:

```bash
printf '%s\n' "$GZ_SIM_RESOURCE_PATH" | tr ':' '\n'
```

We're looking for paths associated with:

```bash
ardupilot_gazebo
ardupilot_gz_description
ardupilot_gz_gazebo
```

We previously verified that the workspace built successfully, so I expect its installed model files to exist. However, we haven't confirmed the parser's resource configuration.

##### **Step B: Verify the installed model files**

First locate the package's installed share directory:

```bash
AP_GAZEBO_SHARE="$(ros2 pkg prefix --share ardupilot_gazebo)"

echo "$AP_GAZEBO_SHARE"
```

Then inspect the model directories:

```bash
for model in iris_with_standoffs gimbal_small_3d iris_with_gimbal; do
    file="$AP_GAZEBO_SHARE/models/$model/model.sdf"

    if [ -f "$file" ]; then
        echo "FOUND: $file"
    else
        echo "MISSING: $file"
    fi
done
```

This is read-only.

If all three files exist, we'll have strong evidence that the failure is associated with resource resolution rather than missing model installations.

If any are missing, we should investigate that specific package's installation before trying another launch.

## Journal checkpoint: November 22, 2026

**Milestone: First Gazebo runtime initialization failure isolated.**

| Component                     | Current status                                    |
| ----------------------------- | ------------------------------------------------- |
| Gazebo Harmonic server        | Running                                           |
| Gazebo GUI under WSL2         | Successfully rendered                             |
| Runway world                  | Loaded                                            |
| Iris model                    | **Not spawned**                                   |
| ArduCopter SITL               | Started, waiting for simulation connection        |
| `robot_state_publisher`       | **Crashes during SDF parsing**                    |
| SDFormat model URI resolution | **Failed for two included models**                |
| TF pipeline                   | No usable transforms observed                     |
| RViz Fixed Frame `odom`       | Unavailable                                       |
| Root-cause hypothesis         | Missing/incomplete SDFormat resource search paths |
| Next validation               | Inspect resource paths and installed models       |

We should also keep this separate from the earlier `sdformat_urdf` unit-test failure involving finite versus infinite joint limits. They involve the same package, but the evidence does not establish that they're causally related.

### **🔍 We found what was missing from the resource paths**

**Your latest output gives us a much more precise diagnosis. The model files exist, and `SDF_PATH` is populated, but both `SDF_PATH` and `GZ_SIM_RESOURCE_PATH` are missing a particular parent directory needed to resolve the `package://` URIs.**

This explains why copying `GZ_SIM_RESOURCE_PATH` into `SDF_PATH` didn't fix the problem.

I also found an independently documented instance of this exact ArduPilot/Gazebo failure, including the same two unresolved Iris model URIs. The reported fix was to add the ArduPilot Gazebo package's `share` parent directory to the resource search path.

#### **The files exist, but the search paths don't match the URIs**

##### **Verify the correct parent directory**

Let's perform one final read-only verification before changing the environment.

In your WSL terminal:

```bash
cd ~/airbyte/ardu_gz_ws

source /opt/ros/humble/setup.bash
source install/setup.bash

AP_GAZEBO_SHARE="$(ros2 pkg prefix --share ardupilot_gazebo)"

AP_RESOURCE_ROOT="$(dirname "$AP_GAZEBO_SHARE")"

echo "$AP_RESOURCE_ROOT"
```

The expected output is:

```bash
/home/sanperez313/airbyte/ardu_gz_ws/install/ardupilot_gazebo/share
```

Now verify that the URI's relative path resolves from this root:

```bash
test -f \
    "$AP_RESOURCE_ROOT/ardupilot_gazebo/models/iris_with_standoffs/model.sdf" \
    && echo "Iris model found"

test -f \
    "$AP_RESOURCE_ROOT/ardupilot_gazebo/models/gimbal_small_3d/model.sdf" \
    && echo "Gimbal model found"
```

We expect:

```bash
Iris model found
Gimbal model found
```

This establishes that we're adding the correct directory, rather than another path that merely looks plausible.

##### **Apply the temporary environment fix**

Assuming those checks succeed, I recommend modifying the two environment variables **only in the terminal from which you'll launch the simulation**.

First, stop the existing simulation normally using `Ctrl+C`.

Then execute:

```bash
cd ~/airbyte/ardu_gz_ws

source /opt/ros/humble/setup.bash
source install/setup.bash

export GZ_VERSION=harmonic

AP_GAZEBO_SHARE="$(ros2 pkg prefix --share ardupilot_gazebo)"
AP_RESOURCE_ROOT="$(dirname "$AP_GAZEBO_SHARE")"

export GZ_SIM_RESOURCE_PATH="$AP_RESOURCE_ROOT${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}"

export SDF_PATH="$AP_RESOURCE_ROOT${SDF_PATH:+:$SDF_PATH}"
```

This preserves the existing search paths while prepending the missing parent directory.

We deliberately aren't replacing or deleting any of your existing entries.

Verify:

```bash
printf 'GZ_SIM_RESOURCE_PATH:\n'
printf '%s\n' "$GZ_SIM_RESOURCE_PATH" | tr ':' '\n'

printf '\nSDF_PATH:\n'
printf '%s\n' "$SDF_PATH" | tr ':' '\n'
```

You should now see the new entry:

```bash
.../install/ardupilot_gazebo/share
```

in **both variables**.

Do not add these exports permanently to `.bashrc` yet. We should first validate that they resolve the issue.

##### **Launch the simulation again 🚁**

From the same terminal where you just exported those variables:

```bash
ros2 launch ardupilot_gz_bringup iris_runway.launch.py
```

We're looking for three specific improvements.

**First:** `robot_state_publisher` should no longer report that it cannot find the two included models.

**Second:** It should remain running rather than terminate with the `Unable to initialize urdf::model` exception.

**Third:** The Iris should appear in Gazebo's Entity Tree.

Once the launch has initialized, open another terminal and check:

```bash
gz model --list
```

We want to see:

```bash
Available models:
    - runway
    - iris
```

Then:

```bash
ros2 node list | grep robot_state_publisher
timeout 10s ros2 topic echo /tf --once
```

**Milestone: Resource-path mismatch identified during first Gazebo runtime integration.**

| Finding                                       | Status                           |
| --------------------------------------------- | -------------------------------- |
| Gazebo Harmonic server                        | Successfully starts              |
| Gazebo GUI under WSL2                         | Successfully renders             |
| Iris model files                              | All three verified on disk       |
| Iris spawned in Gazebo                        | No                               |
| `robot_state_publisher`                       | Crashes                          |
| `sdformat_urdf` URI resolution                | Two model includes unresolved    |
| `SDF_PATH` present                            | Confirmed                        |
| `GZ_SIM_RESOURCE_PATH` present                | Confirmed                        |
| Required `ardupilot_gazebo/share` search root | Missing from both variables      |
| Proposed correction                           | Prepend missing parent directory |
| Validation of correction                      | Pending                          |

**Engineering lesson:** A populated environment variable does not guarantee that its paths are suitable for the resource URIs being resolved.

This is particularly important in ROS 2 and Gazebo because multiple mechanisms coexist: the ROS package index, `package://` URIs, `model://` URIs, and Gazebo's resource search paths.

The model files can be perfectly installed while a parser still fails to locate them because its search roots are configured at the wrong directory level.

We're very close to identifying whether this is the final obstacle to spawning the drone. The code has compiled, the DDS tests have passed, Gazebo renders, and the missing resources are sitting exactly where they should be. We just need the resolver to know where to look. 🔧

### **🚁 Milestone achieved: Iris is running in Gazebo Harmonic!**

**We can officially record our first successful Iris model spawn in the AirByte Robotics Development Environment Journal.** This is a substantial milestone in our transition to ROS 2 and Gazebo Harmonic.

#### **Milestone: First successful Iris simulation in Gazebo Harmonic**

##### **Confirmed achievements**

- Successfully launched Gazebo Harmonic 8.15.0 under WSL2 Ubuntu 22.04.
- Gazebo GUI rendered successfully.
- Corrected resource lookup by prepending the `ardupilot_gazebo/share` directory to `SDF_PATH` and `GZ_SIM_RESOURCE_PATH`.
- Successfully spawned the Iris quadcopter.
- Confirmed that `robot_state_publisher` remains operational.
- Received a ROS 2 TF transform from `odom` to `base_link`.
- Identified several nonfatal SDF, URDF, and graphical warnings.

##### **Outstanding investigations**

- Confirm sustained ArduCopter/Gazebo communication.
- Verify ArduPilot DDS topics and services.
- Validate actual IMU, odometry, GPS, and camera message streams.
- Determine why RTF decreased from approximately 100% without Iris to approximately 56% with Iris.
- Compare graphical and headless performance.
- Retain previously documented source lint failures for future upstream contributions.

##### **Next milestone**

**Complete the first controlled flight in simulation.**

Before issuing takeoff commands, we'll verify that ArduCopter has initialized properly, that its sensor feedback is updating, and that its control connection is stable.

One final engineering distinction matters here: **model spawning is now validated, but full flight-control integration is not yet validated.** The first successful arm, takeoff, hover, and landing will establish that next level of functionality.

For AirByte, that's the point where this environment becomes a genuinely useful flight-control development platform rather than a very elaborate way to display a quadcopter on a runway. 🚁

### **🚁 AirByte SITL: GPU performance, memory, and readiness for our first takeoff**

Your latest measurements are especially useful because they establish something we previously couldn't confirm:

**Gazebo is using your NVIDIA RTX 4070 Laptop GPU through hardware-accelerated OpenGL, and your ArduPilot DDS interface is now publishing its topics and exposing its services.**

We also have a much better picture of why Gazebo slows down when the Iris model is present.

I agree with your decision to postpone the headless performance comparison and prioritize the first simulated flight. There are just a couple of checks worth performing before arming.

Your environment is especially interesting because Gazebo runs through this graphics stack:

```m
Gazebo GUI / Ogre2
        ↓
OpenGL
        ↓
Mesa 23.2.1
        ↓
D3D12 graphics backend
        ↓
WSLg / Windows graphics stack
        ↓
NVIDIA RTX 4070 Laptop GPU
```

Your `glxinfo` output confirms:

```bash
Device: D3D12 (NVIDIA GeForce RTX 4070 Laptop GPU)
Accelerated: yes

OpenGL renderer string:
D3D12 (NVIDIA GeForce RTX 4070 Laptop GPU)
```

That is excellent news. We aren't relying on the CPU-only `llvmpipe` renderer.

#### **Understanding your GPU's different memory capacities**

You reported these values from Windows Task Manager:

| Memory category          | Reported capacity |
| ------------------------ | ----------------- |
| Dedicated GPU memory     | **8 GB**          |
| Shared GPU memory        | **18 GB**         |
| GPU memory               | **26 GB**         |
| Hardware-reserved memory | **244 MB**        |

These categories do not all represent physical memory installed on your graphics card.

## Journal checkpoint: November 23, 2026

### **Milestone: GPU acceleration, ROS 2 sensor streaming, and DDS discovery validated**

#### **Confirmed**

- NVIDIA RTX 4070 Laptop GPU selected by Mesa D3D12.
- Hardware-accelerated OpenGL verified.
- Approximately 8 GB physical dedicated VRAM available.
- NVIDIA GPU utilization measured at approximately 24–26%.
- Gazebo GUI performs more responsively at its smaller window size.
- Gazebo server RTF measured at approximately 60–75%, depending on observation.
- IMU messages received at approximately 587 Hz.
- Odometry messages received at approximately 31.9 Hz.
- Camera images received at approximately 3 Hz.
- ArduPilot DDS topics and services successfully discovered.
- Gazebo server is the largest CPU consumer among the inspected simulation processes.

#### **Deferred optimization work**

- Headless versus graphical RTF comparison.
- Controlled comparison of Gazebo GUI window sizes.
- Investigation of the Gazebo GUI's approximately 9 GiB RSS.
- Further CPU/GPU bottleneck profiling.
- Camera update-rate optimization.
- Detailed wall-clock versus simulation-time sensor-rate analysis.

These are deferred investigations, not completed tests.

#### **Next milestone: First successful simulated flight**

Our immediate objective is to:

1. Verify ArduPilot DDS status and pass prearm checks.
2. Switch to GUIDED mode.
3. Arm the Iris.
4. Take off to approximately 2 meters.
5. Observe stable hovering and complete a controlled landing.

**My recommendation is to proceed with this first flight sequence.** Your environment is sufficiently functional to justify the experiment, and we've gathered useful performance baselines without introducing additional configuration changes.

Once the Iris completes its first controlled takeoff and landing, we'll have validated something much more valuable than successful installation: **the complete command-to-flight-control loop between ROS 2, ArduPilot SITL, and Gazebo Harmonic.**

**🚁 Milestone achieved: First successful ROS 2-controlled flight!**

**We've now demonstrated the command-to-flight-control loop between ROS 2, ArduPilot SITL, and Gazebo Harmonic.**

More importantly, we have evidence from three independent layers:

- **ROS 2:** Services accepted the flight-mode changes.
- **ArduPilot:** The flight controller reported successful arming and takeoff requests.
- **Gazebo:** The aircraft actually ascended, with its position and velocity observable through the simulator.

You also witnessed the complete sequence in both Gazebo and RViz.

That's considerably stronger evidence than merely having the simulator launch successfully.

**First successful ROS 2-controlled simulated flight**
**Milestone achieved: Full ROS 2 → ArduPilot SITL → Gazebo Harmonic command-to-motion loop demonstrated.**

Confirmed achievements:

- ROS 2 service interfaces discovered with their expected types.
- ArduPilot status and filtered-pose messages received.
- Prearm check passed.
- GUIDED mode successfully activated through DDS.
- Motor arming accepted and confirmed by ArduPilot.
- Takeoff request accepted.
- Iris ascended to approximately 2.19 m in Gazebo.
- Gazebo model pose and ROS 2 odometry were closely consistent.
- Vehicle exhibited a stable hover during observation.
- LAND mode successfully activated through DDS.
- User visually confirmed a smooth descent and landing in Gazebo and RViz.

**Remaining verification:** Capture the final `armed=false` and `flying=false` state after landing.

#### **Next milestone: Simulated ArUco target acquisition**

Our next development objective is to prepare a downward-facing camera and physical-scale ArUco marker inside Gazebo, then run AirByte's detector against the simulated image stream.

Once detection and pose estimation are reliable, we'll progress to alignment and precision descent.

##### **Overall assessment**

I don't see a reason to delay precision-landing development. We have a working simulation, confirmed command acceptance, observable vehicle motion, and functioning ROS 2 sensor communication.

The next meaningful step is **to inspect the camera configuration and build our first simulated ArUco landing target**.

After spending this much effort getting ROS 2, Gazebo, DDS, and ArduPilot to agree on the existence of one quadcopter, we finally have the foundation to test the algorithms we actually care about. 🚁

### **AirByte PL in ROS 2: Architecture and development blueprint**

State Transitions Flowchart V0.1

```mermaid
flowchart TD
    A([Mission authorized]) --> B[INACTIVE]
    B -->|Begin PL sequence| C[SEARCHING]

    C -->|Reliable target acquired| D[POSITION_ALIGN]
    C -->|Insufficient observations| C

    D -->|XY stable and within tolerance| E[ORIENTATION_ALIGN]
    E -->|Yaw stable and within tolerance| F[VERIFY_ALIGNMENT]

    F -->|XY or yaw outside tolerance| D
    F -->|All alignment guards pass| G[PRECISION_DESCENT]

    G -->|Landed state detected| H[VERIFY_LANDING]
    H -->|Disarmed and not flying| I([MISSION_END])

    D -->|Target lost or stale| J[HOLD]
    E -->|Target lost or stale| J
    F -->|Target lost or stale| J

    J -->|Reacquisition permitted| C
    J -->|Recovery timeout| K([ABORT])

    C -->|Operator abort| K
    G -.->|Descent fault or operator takeover| K
```

Initial test strategy

**Phase A:** Deterministic sm tests using scripted observations and a mock vehicle adapter.

**Phase B:** Closed-loop SITL tests using Gazebo vehicle pose and a virtual, fixed target pose.

**Phase C:** Replace Gazebo-derived observations with simulated ArUco observations.

**Phase D:** Integrate the downward-facing lidar and validate full ArduPilot precision descent.

Acceptance criteria for v0.1

The first version is complete when it can reliably traverse the intended states using scripted inputs, reject invalid transitions, handle target loss, prevent stale-data advancement, verify post-yaw alignment, and produce a reproducible transition log.

No claim of physical positioning accuracy or precision-landing performance is made at this stage.

#### **How Route 2 connects to the actual controllers**

I'd separate the software into three interfaces:

| Interface          | Responsibility                          | Initial implementation   |
| ------------------ | --------------------------------------- | ------------------------ |
| Observation source | Produces target pose/error and validity | Scripted input generator |
| sm                 | Evaluates guards and performs sts       | Pure Python logic        |
| Vehicle adapter    | Executes requested commands             | Mock command recorder    |

The controllers remain separate from the sm.

For example, our first scripted test could generate this progression:

| Observation              | X error | Y error | Yaw error | Expected sm behavior                        |
| ------------------------ | ------- | ------- | --------- | ------------------------------------------- |
| Target absent            | Unknown | Unknown | Unknown   | Remain in `SEARCHING`                       |
| Target reliably acquired | +0.50 m | -0.30 m | +15°      | Enter `POSITION_ALIGN`                      |
| Position improving       | +0.20 m | -0.10 m | +15°      | Remain in `POSITION_ALIGN`                  |
| Position stable          | +0.03 m | -0.02 m | +15°      | Enter `ORIENTATION_ALIGN`                   |
| Yaw improving            | +0.03 m | -0.02 m | +5°       | Remain in `ORIENTATION_ALIGN`               |
| Yaw aligned              | +0.04 m | -0.02 m | +1°       | Enter `VERIFY_ALIGNMENT`                    |
| All errors stable        | +0.04 m | -0.02 m | +1°       | Authorize descent only if other guards pass |

This is illustrative test data, not an actual measured flight.

It lets us verify the exact sequence of decisions and whether the controllers are called under the right conditions.

Then we'll add adverse scenarios: target loss, wrong marker IDs, stale observations, yaw wrapping near ±180°, command failure, and renewed XY error after rotating.

**MAVROS or our own ROS 2-to-MAVLink interface?**

I checked this because it could save us considerable development effort.

**MAVROS already supports ROS 2 Humble.** The current ROS 2 implementation includes a `landing_target` plugin.

Its documented interface accepts `mavros_msgs/msg/LandingTarget` messages and forwards the corresponding MAVLink `LANDING_TARGET` messages to the flight controller.

That means we don't need to invent a complete MAVROS2 implementation.

I would prioritize the existing MAVROS 2 interface over building our own MAVLink bridge.

For now, we can continue using the ArduPilot DDS interfaces we've already validated for flight modes, arming, and other supported actions.

When we reach actual PL integration, we can evaluate MAVROS's landing-target plugin against a narrower `pymavlink` implementation.

The important architectural rule is that the sm should not care which transport sends `LANDING_TARGET`.

It should request a target update through an interface, and the selected adapter should handle MAVLink serialization, transmission, and diagnostics.

We'll also need to prevent competing control interfaces from issuing contradictory commands.

That's a much smaller and more maintainable problem than rebuilding MAVROS.

#### **Our immediate development order**

I would now prioritize the work as follows:

1. **Preserve the functioning environment.** Initialize the AirByte sim repository, export the exact upstream revisions, capture local modifications, and document the successful Iris flight.
2. **Implement sm v0.1 independently.** Build a pure Python state-transition engine, scripted observation source, mock vehicle adapter, and automated tests.
3. **Connect to Gazebo-derived errors.** Use the vehicle's simulated pose and a virtual landing target to validate actual closed-loop alignment.
4. **Recover the legacy project.** Extract the `.ova` and identify reusable ArUco worlds, sensor SDFs, launch files, and controller logic.
5. **Add realistic perception.** Integrate the downward-facing camera, ArUco marker, rangefinder, and MAVLink PL path.

This is one implementation sequence with distinct validation gates. We don't need to solve all five stages at once.

## Journal checkpoint: November 24, 2026

**Milestone:** Transition from infrastructure validation to autonomous PL software development.

**Confirmed previous achievement:** The ROS 2 → ArduPilot SITL → Gazebo Harmonic command-to-motion loop successfully controlled Iris through takeoff, hover, and landing.

**Architectural decision:** Adopt Route 2, beginning with deterministic scripted observations, followed by Gazebo-derived closed-loop observations.

**New artifacts:** Initial sm v0.1 specification, editable flowchart, and reproducible-environment repository scaffold.

**Deferred:** Realistic lidar and camera simulation, ArUco world migration, headless performance benchmarking, and the remaining upstream lint contributions.

**Important unresolved design decisions:** The exact coordinate-frame convention for lateral pose errors, controller command ownership, stable-alignment thresholds, and target-loss behavior during descent remain to be validated before closed-loop flight.

Our next concrete task should be **preserving the current environment and implementing the sm's pure transition logic**.

That's a sound foundation for developing increasingly sophisticated controllers without paying for mistakes in damaged hardware. And unlike the old `.ova` approach, we'll be able to inspect exactly what changed between each successful milestone.&#x20;

### **AirByte: Git architecture, ROS 2 workspaces, and the PL communication pipeline**

**Is our `ardu_gz_ws.repos` file basically a duplicate?**

It will probably describe largely the same repository set, but it records something different.

Compare their purposes:

|                                   | AP wiki manifest                  | Our exact export             |
| --------------------------------- | --------------------------------- | ---------------------------- |
| Repository identities             | Yes                               | Yes                          |
| Repository locations              | Yes                               | Yes                          |
| Revisions                         | Defined by upstream manifest      | Actual checked-out revisions |
| Tracks future upstream updates    | Depending on its revision entries | No, deliberately pinned      |
| Preserves uncommitted edits       | No                                | No                           |
| Records our WSL resource-path fix | No                                | No                           |
| Documents our successful flight   | No                                | No                           |

The export is useful because a branch's latest commit can change between today and a future installation.

If you rebuild a year from now using only the installation tutorial, the resulting source revisions may differ.

With our exact export, we can recreate the source checkout much more precisely, provided the referenced commits remain accessible.

#### **Creating the workspace Git repo**

I will be reusing my `Robotics-UAV-PL` repository, organizing the legacy files and new sim work into separate directories, and keeping that repository alongside `ardu_gz_ws`.

The project has a natural division:

- **Legacy work:** ROS 1, Gazebo Classic, original ArUco environments, models, and launch files.
- **Current work:** ROS 2 Humble, Gazebo Harmonic, ArduPilot SITL, controllers, sm, and tests.

These belong to the same engineering effort, even though the underlying simulation technologies differ.

**Git organization:**

```m
~/airbyte/
│
├── ardu_gz_ws/                  ← Existing, working ROS 2 workspace
│   ├── src/
│   │   ├── ardupilot/
│   │   ├── ardupilot_gz/
│   │   ├── ardupilot_gazebo/
│   │   ├── ros_gz/
│   │   └── ...
│   ├── build/
│   ├── install/
│   └── log/
│
└── Robotics-UAV-PL/             ← Your Git repository
    ├── .git/
    ├── README.md
    │
    ├── legacy/
    │   ├── models/
    │   ├── worlds/
    │   ├── launch/
    │   └── ...
    │
    └── sim/
        ├── docs/
        ├── env/
        ├── scripts/
        ├── patches/
        ├── tests/
        └── ...
```

The directories under `legacy/` are illustrative. We should preserve the original paths of the existing files until we've inspected their dependencies.

**The `Robotics-UAV-PL` repository would be the authoritative source for our own PL application, tests, documentation, and simulation assets.**

Meanwhile, `ardu_gz_ws` remains the existing environment where we build and run upstream ArduPilot/Gazebo packages.

I keep these as siblings rather than putting one inside the other.

This is a conventional and maintainable approach.

**What happens when we develop ROS 2 packages?**

Eventually, we'll want our PL implementation to be a genuine ROS 2 package, with `package.xml`, launch files, and tests.

At that point, I recommend creating a small, separate application workspace **inside our own Git repository**:

```m
Robotics-UAV-PL/
└── sim/
    └── ros_ws/
        ├── src/
        │   └── airbyte_pl/
        │       ├── package.xml
        │       ├── setup.py
        │       ├── airbyte_pl/
        │       └── test/
        │
        ├── build/       ← Git-ignored
        ├── install/     ← Git-ignored
        └── log/         ← Git-ignored
```

Then our environment would have three layers:

```mermaid
flowchart TB
    A["AirByte application overlay
    Robotics-UAV-PL/sim/ros_ws/install"]
    B["ArduPilot/Gazebo overlay
    ardu_gz_ws/install"]
    C["ROS 2 Humble underlay
    /opt/ros/humble"]

    A -->|Built against and sources| B
    B -->|Built against and sources| C
```

We will build it with the existing environment sourced:

```bash
source /opt/ros/humble/setup.bash
source ~/airbyte/ardu_gz_ws/install/setup.bash

cd ~/airbyte/Robotics-UAV-PL/sim/ros_ws

colcon build
```

And use it by sourcing the layers in order:

```bash
source /opt/ros/humble/setup.bash
source ~/airbyte/ardu_gz_ws/install/setup.bash
source ~/airbyte/Robotics-UAV-PL/sim/ros_ws/install/setup.bash
```

This is cleaner than mixing our application code into the ArduPilot source workspace.

It also means we can rebuild our PL application repeatedly without unnecessarily rebuilding ArduPilot or Gazebo.

**One important detail:** We'll configure `.gitignore` to exclude the generated `build/`, `install/`, and `log/` directories, while tracking the ROS package's source files.

We don't need to create this additional workspace today. Our first sm implementation can begin as a normal, ROS-independent Python package with unit tests.

**What role will AP DDS play in the ROS 2-to-MAVLink PL pipeline?**

This is the other major architectural question, and it's important because we now have **two communication systems capable of interacting with the same flight controller**.

They serve different purposes.

**AP DDS is not automatically a MAVLink bridge:**

Your current sim has a native AP DDS interface, which we already used successfully.

It exposes ROS 2 topics such as:

```bash
/ap/v1/status
/ap/v1/pose/filtered
/ap/v1/imu/experimental/data
/ap/v1/twist/filtered
```

And services such as:

```bash
/ap/v1/mode_switch
/ap/v1/arm_motors
/ap/v1/experimental/takeoff
```

AP DDS maps selected ArduPilot capabilities into ROS 2 interfaces. The official interface documentation describes sensor data, filtered pose, control topics, and command services.

But the currently documented interfaces do **not** provide a dedicated ROS 2 `LANDING_TARGET` subscription.

Therefore, we should not assume that publishing target pose errors over AP DDS will cause ArduPilot's precision-landing library to receive them.

#### **Where MAVROS fits**

MAVROS provides a ROS 2-to-MAVLink bridge.

Its existing `landing_target` plugin subscribes to ROS 2 target messages and creates MAVLink `LANDING_TARGET` messages for the flight controller. It supports both a raw `mavros_msgs/msg/LandingTarget` interface and a pose-based interface.&#x20;

[MAVROS a MAVLink to ROS2 bridge](https://www.google.com/s2/favicons?domain=https://mavros.readthedocs.io\&sz=32)

This gives us the following architecture:

```mermaid
flowchart TD
    A["Scripted pose generator
    Later: Gazebo truth or ArUco"] --> B["Target observation adapter"]

    B --> C["AirByte PL state machine"]

    C --> D["Position and yaw controllers"]
    C --> E["AP DDS adapter"]
    E --> F["Mode changes, status and other
    supported ROS 2 commands"]

    B --> G["Landing target adapter"]
    G --> H["MAVROS 2 landing_target plugin"]
    H --> I["MAVLink LANDING_TARGET"]

    F --> J["ArduPilot SITL"]
    I --> J

    J --> K["Flight control and PL subsystem"]
    K --> L["Gazebo vehicle dynamics"]
    L --> A
```

There are two important design choices here.

**First, AP DDS remains useful even when we introduce MAVROS.**

It can provide vehicle status, pose, mode control, arming state, and other supported telemetry. This means our application doesn't need to abandon the interfaces we've already validated.

**Second, the landing-target adapter should be independent of the sm.**

Our sm should decide *when* target measurements are valid and whether PL should be active.

The adapter should handle the transport-specific work of converting those observations into the representation expected by ArduPilot.

For example:

```python
observation = TargetObservation(error_x_m=0.12, error_y_m=-0.08, error_yaw_deg=4.0, distance_m=2.5, valid=True,)
```

This object is illustrative, not a finalized interface.

The landing-target adapter would convert the relevant target geometry into MAVLink's required coordinate frame and units.

It would not simply copy `error_x_m`, `error_y_m`, and `error_yaw_deg` into arbitrary MAVLink fields.

A target-relative yaw error used by our orientation controller is not equivalent to every `LANDING_TARGET` field. MAVLink has specific semantics for target angles, position, distance, frame, and validity.

We'll define those transformations explicitly before enabling actual PL descent.

**Does AP DDS participate in creating `LANDING_TARGET`?**

**Not directly in the architecture I recommend.**

It participates in supervisory control and telemetry:

- Reporting flight-controller state.
- Confirming mode changes.
- Providing status for sm guards.
- Issuing supported movement or navigation commands when appropriate.

The MAVLink adapter handles `LANDING_TARGET` publication.

That is a clean separation of responsibilities.

**One issue we'll need to manage:**  Two control interfaces

Using AP DDS and MAVROS simultaneously is technically reasonable, but we need a clear command-ownership policy.

For example, during a PL operation:

- The sm authorizes a flight-mode change through AP DDS.
- The landing-target adapter publishes measurements through MAVROS.
- ArduPilot controls the aircraft using the active flight mode and those measurements.

We should avoid having independent ROS 2 components issue contradictory flight-mode or movement commands.

Also, MAVROS will need its own MAVLink connection to SITL. Your current launch already runs MAVProxy with UDP outputs, so we'll inspect those endpoints and their routing before selecting a MAVROS connection string.

We should not assume that the existing `/ap/v1/` topics are themselves a MAVLink transport.

That is far more valuable than reproducing commands already maintained upstream.

**Final architectural recommendation:**

We've now separated three things that should remain independent.

| Component                             | Where it lives                             | Version control strategy             |
| ------------------------------------- | ------------------------------------------ | ------------------------------------ |
| AP and Gazebo upstream source         | `~/airbyte/ardu_gz_ws/src/`                | Individual upstream Git repositories |
| AirByte's PL software                 | `~/airbyte/Robotics-UAV-PL/`               | Your existing GitHub repository      |
| Environment configuration and journal | `Robotics-UAV-PL/sim/env/` and `sim/docs/` | Versioned alongside the PL project   |

As we begin developing the controllers, our application will initially be able to run outside the existing ROS workspace.

Later, when we create the ROS 2 package, we'll build it as a small application overlay that depends on the already-built ArduPilot/Gazebo overlay.

For communication, we'll use AP DDS for supported flight-controller telemetry and commands, and an adapter such as MAVROS 2 for MAVLink `LANDING_TARGET` publication.

And for preserving the environment, we'll keep exact source revisions, a short record of deviations from the AP wiki, and the journal documenting our successful tests.

**My preferred immediate sequence is to resolve the small upstream CMake contribution first, organize the existing `Robotics-UAV-PL` repository, then implement our first independently testable sm.**

That gives us clean source control before the PL code starts growing, without disrupting the working sim environment.

### **AirByte's Current Architecture**

```mermaid
flowchart TD
    A["VideoStream
    Camera acquisition thread"] --> B["ArucoDetector
    Vision processing thread"]

    B --> C["Pose errors"]
    B --> D["Detection statistics"]
    B --> E["Selected marker"]
    B --> F["MAVLink LANDING_TARGET"]

    C --> G["testThreadPL
    Main thread and state machine"]
    D --> G
    E --> G

    G --> H["Position alignment"]
    G --> I["Orientation alignment"]
    G --> J["Flight modes and mission control"]

    F --> K["DroneKit / ArduPilot"]
    H --> K
    I --> K
    J --> K
```

#### **Target Division**

The `ArucoDetector` class currently does much more than detect, i.e., it does a lot more than simply call `cv2.aruco.detectMarkers()`.

It owns camera acquisition, marker selection, pose estimation, detection statistics, a worker thread, and MAVLink landing-target transmission. It even stores the PL state.

Consequently, I need to improve the architecture by separating those responsibilities. Hence, our targeted division of tasks could be the following:

| Component | Responsibility |
| -------------------------------------- | ----------------------------------------------- |
| video_stream.py | Acquire and timestamp camera frames |
| aruco_detector.py | Detect markers and estimate target pose |
| perception_worker.py | Coordinate perception updates and publish observations |
| state_machine.py | Own the PL state and evaluate sts |
| position_controller.py | Execute lateral-alignment strategy |
| orientation_controller.py | Execute yaw-alignment strategy |
| landing_target_adapter.py | Convert validated observations into MAVLink messages |
| vehicle_adapter.py | Abstract DroneKit, DDS, and mock vehicle operations |

This allows the perception worker to be replaced by a synthetic observation generator without changing the sm.

#### **Target Command Verification Policy**

I will be giving each controller a command lifecycle with three distinct stages.

```mermaid
flowchart TD
    A["State machine requests action"] --> B["Controller issues command"]
    B --> C{"Command accepted?"}

    C -->|No| D["Retry, recover or abort"]
    C -->|Yes| E["Wait for new telemetry or observations"]

    E --> F{"Goal achieved?"}
    F -->|No, within timeout| E
    F -->|Timeout| D

    F -->|Yes| G{"Stable for required period?"}
    G -->|No| E
    G -->|Yes| H["Authorize state transition"]
```

Notice that accepting a command is not the same as reaching the desired state.

For example, when AP acknowledges a `MAV_CMD_CONDITION_YAW` command, it tells us whether the command was accepted. It does not prove that the vehicle has completed its rotation.

We therefore need **state-specific completion evidence**.

| Controller action | Command acceptance | Completion evidence |
| --- | --- | --- |
| Switch to GUIDED | DDS service returns success | Fresh AP status reports GUIDED |
| Enable precision loiter | Switching/activation request succeeds | Required flight mode and precision-loiter state confirmed where observable |
| Align position | Position-control operation accepted/active | Fresh X/Y errors remain within tolerance |
| Align yaw | Yaw command accepted | Fresh yaw error within tolerance, with low angular velocity |
| Begin PL descent | LAND request accepted | Actual descent begins and remains authorized |
| Finish landing | LAND command accepted | Landed/not-flying state confirmed and disarmed |

##### **A concrete example: Orientation alignment**

Suppose the drone observes:

```python
yaw_deg = 18.0
```

The sm enters `ORIENTATION_ALIGN`.

Our orientation controller issues the appropriate yaw command and records:

```python
command_issued_at = time.monotonic()
```

The controller then waits for post-command observations.

Imagine receiving the following measurements:

Paste this over the tab-separated block at lines 1837–1843:

| Observation | Yaw error | Interpretation |
| --- | --- | --- |
| Before command | +18.0° | Alignment required |
| After command | +12.0° | Improving |
| After command | +5.0° | Improving |
| After command | +1.5° | Within provisional tolerance |
| After command | +1.2° | Still aligned |
| After command | +0.9° | Still aligned |

Ask mode is still on, so this is the formatted table only. Switch to Agent mode if you want it written into the file.

We could require several consecutive, fresh observations inside the tolerance before authorizing the next state.

Those measurements must genuinely be newer than the command. We also need to avoid mixing ROS simulated timestamps with Python's monotonic clock without a defined conversion.

##### **Proposed Implementation Pattern**

```python
from dataclasses import dataclass
from enum import Enum, auto


class CommandStatus(Enum):
    IDLE = auto()
    PENDING = auto()
    ACCEPTED = auto()
    REJECTED = auto()
    COMPLETED = auto()
    TIMED_OUT = auto()


@dataclass
class CommandExecution:
    command_id: int
    status: CommandStatus
    issued_at: float
    completed_at: float | None = None
```

This is an initial representation, not a complete flight-command implementation.

The controller manages the command lifecycle. The sm decides whether the resulting evidence permits a transition.

E.g.,

```python
if (
    orientation_command.status == CommandStatus.ACCEPTED
    and observation_is_fresh
    and yaw_error_within_tolerance
    and yaw_alignment_is_stable
):
    orientation_command.status = CommandStatus.COMPLETED
```

In the actual implementation, stable alignment would be calculated over multiple new observations, not from a single Boolean.

## Journal checkpoint: December 5, 2026

### **Milestone: Programming Starts w/ Concrete Specifications**

We will now generate a concrete definition of our programming goals, which will lay the foundation for our Precision Landing Simulation. Note the following State machine specification followed by state transition policy specifications.

#### AirByte Precision Landing State Machine

**Specification:** v0.1  
**Status:** Proposed architecture  
**Environment:** ROS 2 Humble + Gazebo Harmonic + ArduPilot SITL  
**Initial approach:** Route 2, synthetic observations

##### Objective

Develop a deterministic, testable State Machine that coordinates target acquisition, lateral positioning, yaw alignment, alignment verification, precision descent, and mission completion.

The State Machine must be independent of the perception mechanism producing its target observations.

Initial testing will use scripted pose errors and a mock vehicle adapter. Subsequent testing will integrate Gazebo-derived observations, real vehicle movement in SITL, and eventually camera-based ArUco detection.

The project's natural division:

- Legacy work: ROS 1, Gazebo Classic, original ArUco environments, models, and launch files.
- Current work: ROS 2 Humble, Gazebo Harmonic, ArduPilot SITL, controllers, State Machine, and tests.

##### State definitions

| State | Purpose |
| --- | --- |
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

##### Target observation interface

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

##### Transition rules

###### SEARCHING → POSITION_ALIGN

Requires a fresh observation stream, correct marker identity, and sufficient detection reliability.

Provisional acquisition gate: 18 successful observations among 20 new observations.

###### POSITION_ALIGN → ORIENTATION_ALIGN

Requires lateral X/Y errors within configurable tolerances and sustained stable alignment.

Issuing a position command does not satisfy this transition.

###### ORIENTATION_ALIGN → VERIFY_ALIGNMENT

Requires yaw error within tolerance using new observations acquired after the yaw command.

###### VERIFY_ALIGNMENT → PRECISION_DESCENT

Requires stable X/Y and yaw alignment, valid sensor information, appropriate vehicle mode and health, and authorization to descend.

If position alignment has degraded, transition back to `POSITION_ALIGN`.

###### PRECISION_DESCENT → VERIFY_LANDING

Requires authoritative indications that the vehicle has landed. Distance alone is insufficient.

###### VERIFY_LANDING → MISSION_END

Requires confirmation that the vehicle is no longer flying and is disarmed.

See the following flow charts for helpful visualizations of the 1. State Machine and 2. the state transitions in simulation/docs/pl-sm-flow-v0.2.png and simulation/docs/pl-sm-sts-flow-v0.1.png, respectively.

##### Failure policies

Stale, missing, malformed, or mismatched observations must not authorize movement or state advancement.

Before descent, target loss leads to a defined HOLD/reacquisition policy.

During descent, target-loss handling must respect the configured ArduPilot PL behavior. The State Machine must not blindly change modes or disarm an airborne vehicle.

All autonomous actuator commands are disabled by default outside a verified SITL test environment.

##### Initial test strategy

**Phase A:** Deterministic State Machine tests using scripted observations and a mock vehicle adapter.

**Phase B:** Closed-loop SITL tests using Gazebo vehicle pose and a virtual, fixed target pose.

**Phase C:** Replace Gazebo-derived observations with simulated ArUco observations.

**Phase D:** Integrate the downward-facing lidar and validate full ArduPilot precision descent.

##### Acceptance criteria for v0.1

The first version is complete when it can reliably traverse the intended states using scripted inputs, reject invalid transitions, handle target loss, prevent stale-data advancement, verify post-yaw alignment, and produce a reproducible transition log.

No claim of physical positioning accuracy or precision-landing performance is made at this stage.

### **Milestone: DroneKit-connected SITL and first controller-level test implementation**

**Objective:** Adapt AirByte's legacy yaw and precision-loiter controllers to a controlled ROS 2 Humble / Gazebo Harmonic / ArduPilot SITL development workflow while retaining a pure state-machine architecture.

#### Confirmed observations

- Local DroneKit `2.9.2` is installed editable in `~/airbyte/dk/venv` from `~/airbyte/dk/dronekit-python`.
- User confirmed that read-only DroneKit connections succeed on both loopback UDP ports `14550` and `14551` with `iris_runway.launch.py`.
- Existing flight-control scripts and diagrams have been preserved in the GitHub `Robotics-UAV-PL` repo under `legacy/` and `simulation/docs/`.
- The current orientation controller's `align_orientation()` returns `None` and prints success even when the inner heading wait times out; the intended Boolean result was not propagated.
- Field DataFlash evidence for the RC7 Precision Loiter override: `RC7_OPTION=39`, `RCIN.C7=2000`, `RCI2.OMask=64` (the channel-7 override bit is set).

#### Revised scope and decisions

- **Position-controller first-stage SITL test**: request/verify LOITER, RC3 throttle safety, RC7 override activation, RC7 release and associated telemetry/log attribution. No simulated marker target or `LANDING_TARGET` required for this command-path test. Lateral position convergence remains an independent later milestone.
- **Orientation-controller first-stage SITL test**: inject a signed yaw error; request/confirm GUIDED; send `MAV_CMD_CONDITION_YAW`; verify sustained convergence of the vehicle's heading. This does not yet prove marker-relative yaw alignment.
- Preserve the command lifecycle: command requested/sent, acceptance/observed state, goal evidence. The state machine independently decides whether a transition is authorized.
- Prefer AirByte-specific SITL `.parm` overrides over changing upstream `ardupilot_gazebo` parameter files. Validate final effective settings because saved SITL EEPROM can override defaults.
- Clear DroneKit overrides with `None` instead of a second PWM command. Safely manage the fallback input when clearing RC3.

#### Source review findings

- `testThreadPL.py` currently sets `SEARCH_MIN_SAMPLES=150` and `SEARCH_MIN_SUCCESS_RATE=.90`. The journal's earlier 18-of-20 gate is a **proposal**, not the latest implemented value.
- Position-error distances from `arucoDetector.py` are in **centimeters**, angular image errors in **radians**, and yaw error in **degrees**. The live branch's use of `z` for yaw is inconsistent with the current four-field distance tuple `(x,y,z,yaw)`.
- ArUco observation freshness and stable-time requirements are not yet implemented; threshold values cannot be inferred from the source.
- The yaw estimator's differing small-marker and large-marker frame transformations require a controlled sign-consistency test.

#### Work completed in this checkpoint

- Generated `simulation/controllers/orientationController.py` v0.3: preserved callable `align_orientation(vehicle,yaw_deg)` with a Boolean that means **heading verified**, plus detailed status reporting, bounded mode/heading waits, input validation and airborne prerequisite.
- Added seven focused unit tests; all seven passed using a fake vehicle/MAVLink backend. This is not a SITL flight result.
- Added a guarded SITL test script that commands GUIDED, arm, takeoff, yaw, and LAND only with an explicit `--sitl-only` option and a loopback UDP endpoint.
- Prepared the neon-roadmap v0.3 design and a detailed controller-review document.

#### Next empirical checkpoint

1. Execute the guarded yaw test in the **actual running Iris SITL instance** and record initial heading, target, post-command heading, reported mode, timeout status, and final disarm.
2. Confirm marker-yaw sign by controlled positive/negative rotations before connecting camera pose to the SM.
3. Prepare the AirByte parameter overlay and inspect final `RC7_OPTION`, `RC9_OPTION`, RC calibration, and available RC telemetry.
4. Implement the position-controller command sequence and verify overrides using live MAVLink and SITL DataFlash log evidence.
5. Keep the high-level `POSITION_ALIGN -> ORIENTATION_ALIGN` gate dependent on separate fresh/stable position observations, not merely on the RC7 activation success.

**Checkpoint classification:** DroneKit↔SITL read-only communication confirmed; yaw controller unit-tested; live SITL yaw movement and RC7 command-attribution testing still pending.

## Journal checkpoint: December 12, 2026

### **Milestone: Synthetic ArUco observations and SITL state-machine transitions operational**

**Objective:** Reproduce the physical AirByte precision-landing application's threaded detector/main-thread interaction in the ROS 2 Humble + Gazebo Harmonic + ArduPilot SITL environment. Replace camera-derived pose estimates with deterministic observations while retaining recognizable `PLState` states, detector helpers, and controller interfaces.

#### Confirmed evidence and observations

1. **DroneKit and vehicle control remain validated.** The local `dronekit` 2.9.2 editable installation communicates with ArduCopter SITL. On December 8, the separate guarded yaw smoke test armed, took off to its configured test threshold, commanded a relative **+20°** yaw, and reported heading convergence: initial **0.8218°**, target **20.8218°**, and final reported **20.9311°** (absolute error approximately **0.1093°**). The log subsequently reported motor disarming after LAND. `command_ack_accepted=None` denotes an unmonitored acknowledgement, **not** rejection.
2. **Synthetic detector-only test passed.** `SITLArucoDetector` was exercised as a background publisher, with the main thread retrieving immutable, new-sequence `ArucoObservation` snapshots. The synthetic scenario supplies `ArucoMarker`, X/Y errors in **centimeters**, signed yaw in **degrees**, detection status, and a sample rate; the worker stamps each publication with a fresh monotonic timestamp and incrementing sequence number. The published snapshot includes detection statistics from the corresponding cycle.
3. **State-transition defect identified and corrected in the proposed patch.** In `sitl_testThreadPL.py`, a `break` immediately after `SEARCHING → ORIENTATION_ALIGN` exited the entire `while` loop before the yaw controller could execute. Additional `break` statements also interrupted later transitions. The outer `finally` previously waited for disarm without necessarily issuing LAND, then closed DroneKit after a timeout. The resulting hover/stall was a **control-flow defect**, not evidence that `Condition.wait()` or `notify_all()` was malfunctioning.
4. **User-reported integration improvement:** After selectively incorporating the state-machine updates, the user confirmed that the current state transitions work. **A new complete terminal trace for that particular integrated build was not supplied**, so this checkpoint does not independently certify every transition, yaw outcome, LAND confirmation, or final disarm for that build. The December 8 separate yaw smoke test remains the recorded command-to-motion measurement.
5. **Current test scope is intentionally narrower than the production PL mission.** The synthetic experiment may proceed from `SEARCHING` directly to `ORIENTATION_ALIGN`, bypassing `POSITION_ALIGN` because X/Y errors are scripted as zero. `PRECISION_DESCENT` currently means ordinary LAND without target-guided descent; no `LANDING_TARGET` stream, camera, OpenCV detection, or rangefinder is required.

#### Implementation and architectural decisions

- **Preserve counterparts, not wholesale rewrites.** Keep the physical script's high-level `precision_landing()` layout, the `PLState` enum and `set_PLState()`/`get_PLState()` helpers, `_record_detection()`, detection-statistics subscriptions, and detector startup/shutdown semantics where useful. Limit changes to dependencies and behavior necessary for SITL.
- **Unified observation interface.** Retain `ArucoMarker`, `SyntheticObservation`, `ArucoObservation`, and `DetectionStats`. The detector's published observation holds marker identity, pose errors, sequence, timestamp, and a same-cycle statistics snapshot. Compatibility aliases allow older `x_error`/`y_error` access while explicitly identifying the units as centimeters.
- **Thread coordination.** A `Condition` provides both mutual exclusion for the shared snapshot and notification to a waiting subscriber. `read_observation(after_sequence=n)` waits for a published sequence **greater than** `n`; this is a latest-value subscriber, not a FIFO guarantee. `stop()` sets the stop event and notifies waiting readers so they need not wait for their timeout. The consumer/main thread still owns mission transitions.
- **One controller command per alignment attempt.** A blocking call to `align_orientation_detailed()` pauses the calling **main thread** while the separate detector worker continues publishing. The main loop must not issue a new yaw command on every iteration. The returned controller result is evidence for an SM decision, not direct evidence of marker-relative convergence.
- **Landing and altitude distinction.** For initial SITL takeoff checks, `vehicle.location.global_relative_frame.alt` is an EKF-derived *relative-to-home* estimate; it is not downward ground range. Do not force-disarm simply because relative altitude is low. LAND should be requested explicitly, and mission completion should await an appropriate disarmed/landed indication. This is a preliminary SITL policy, not a replacement for the physical mission's rangefinder/landing verification.

#### Current test-state model

```mermaid
flowchart TD
    I[INACTIVE] --> S[SEARCHING]
    S -->|Synthetic target available| O[ORIENTATION_ALIGN]
    O -->|Yaw command and heading verified| D[PRECISION_DESCENT: LAND only]
    D -->|ArduPilot reports disarmed| M[MISSION_END]
    O -->|Failure| F[Safe landing / failure handling]
    S -->|No valid target| S
```

**Important:** The diagram records the intended *initial synthetic SITL experiment*. The broader production specification still includes `POSITION_ALIGN`, `VERIFY_ALIGNMENT`, `VERIFY_LANDING`, `HOLD`, and other failure transitions. Those were not exercised by this minimal test.

#### Testing scope and remaining evidence

| Check | Status | Evidence boundary |
| --- | --- | --- |
| Editable DroneKit import and SITL UDP connection | Confirmed previously | Interpreter/package and successful telemetry tests |
| +20° yaw command and simulated heading convergence | Confirmed December 8 | Heading error ~0.1093°; separate smoke-test log |
| Threaded synthetic publisher and main-thread consumption | User-confirmed detector-only run | Synthetic input, not camera perception |
| Corrected state progression | User reports working after selective integration | No new full integrated flight log attached |
| `POSITION_ALIGN` / Precision Loiter AUX commands | Pending | Planned next controller milestone |
| 150-sample / 90% reliability gate and target-loss recovery | Deferred for initial experiment | Not validated by four-sample or always-detected scenarios |
| Marker-relative yaw re-observation after command | Deferred | Heading convergence alone is insufficient |
| Real lidar, ArUco camera, and `LANDING_TARGET` guidance | Deferred | Perception-pipeline phase |

#### Next milestone: Position-controller command-path validation

1. Preserve the working SITL and orientation-controller baseline in Git before changing it further.
2. Adapt the physical `positionController.py` with minimal changes to its public methods and control sequence; do not imply that mock X/Y errors produce actual Precision Loiter movement.
3. Verify effective SITL configuration (`RC7_OPTION=39`, relevant channel calibration and `RC_OPTIONS`/`RC_OVERRIDE_TIME` policies) with an AirByte-owned parameter file where appropriate.
4. Exercise LOITER mode confirmation, the required throttle-input safeguard, RC7 high activation, and override release. Compare live `RC_CHANNELS`/DroneKit readback with SITL DataFlash `RCIN.C7` and `RCI2.OMask` (RC7 bit = 64). Keep *AUX input verified* separate from *lateral target alignment verified*.
5. Retain the backlog: post-command telemetry timestamps, observer freshness enforcement, command acknowledgement correlation, full recovery/HOLD policies, and the future migration of relevant SITL improvements back into the physical scripts.

**Checkpoint classification:** Synthetic observation producer/consumer test passed; +20° SITL yaw motion independently recorded; selectively revised SM state transitions reported working; integrated end-to-end evidence and Precision Loiter command-path validation remain to be captured.


## Journal checkpoint: December 12, 2026

### **Milestone: Synthetic Perception and SITL State Machine Integration 🚁**

**Objective:** Develop and validate a threaded synthetic perception pipeline that reproduces the fundamental behavior of the physical AirByte precision-landing application while operating within ROS 2 Humble, Gazebo Harmonic, and ArduPilot SITL.

The implementation retains the physical application's state-machine structure and familiar controller interfaces while replacing camera-based perception with deterministic synthetic observations.

#### Confirmed achievements

**1. First successful orientation-controller SITL flight**

On December 8, the upgraded orientation controller successfully executed a commanded +20° yaw maneuver.

Recorded results:

| Measurement | Value |
|---|---|
| Initial heading | 0.8218° |
| Target heading | 20.8218° |
| Final heading | 20.9311° |
| Absolute heading error | 0.1093° |
| Controller result | `HEADING_VERIFIED` |

The drone successfully armed, took off, rotated, and subsequently reported disarming after LAND.

This verifies the DroneKit-to-ArduPilot command-to-motion pipeline for the tested yaw maneuver. It does not establish marker-relative alignment.

**2. Threaded synthetic perception implemented**

The new `SITLArucoDetector` produces immutable `ArucoObservation` snapshots containing:

- Marker identity and physical dimensions.
- Synthetic X/Y position errors and yaw error.
- Detection status and statistical information.
- Monotonic timestamps.
- Incrementing observation sequence numbers.

The detector publishes observations continuously from a background thread. The main thread retrieves snapshots using `read_observation()`.

The detector-only experiment was successfully executed.

**3. State-machine execution defect identified**

The initial SITL state machine incorrectly used `break` after transitioning from `SEARCHING` to `ORIENTATION_ALIGN`.

This terminated the entire processing loop before the orientation controller could execute.

The defect was identified as a control-flow error rather than a thread-synchronization problem.

The proposed correction uses appropriate state progression, preserving execution of subsequent state handlers.

**4. State-transition implementation validated**

After selectively integrating the proposed corrections, the current state-transition implementation was reported working in SITL.

The implementation preserves the original `PLState` enum, state getter/setter methods, detector statistics, and main-thread orchestration pattern.

A complete new terminal trace was not supplied, so individual results from the latest integrated flight remain to be documented separately.

#### Architectural decisions

The synthetic detector will preserve the original application's observation-subscription philosophy while consolidating separately published pose estimates and detection statistics into one coherent observation structure.

The `Condition` synchronization mechanism supports blocking reads of newly published observations without requiring continuous polling.

The orientation controller may execute synchronously within the main thread during initial testing, while the independent synthetic perception worker continues publishing.

The state machine must ensure that a controller is invoked only once per authorized alignment attempt.

#### Simulation-specific behavior

The current simulation substitutes deterministic synthetic observations for camera-based ArUco perception.

For preliminary takeoff-height checks, the application uses ArduPilot's EKF-derived altitude relative to home instead of the physical drone's downward-facing rangefinder.

This substitution is specific to the current simulation and must not be interpreted as equivalent to ground-clearance measurement.

The initial state-machine experiment also bypasses `POSITION_ALIGN`, and `PRECISION_DESCENT` currently executes an ordinary LAND operation without precision-landing target guidance.

#### Next milestone: Position Controller

Develop the SITL-compatible position controller while preserving the verified structure of its physical counterpart.

The first experiment will validate command execution rather than lateral vehicle movement.

Required verification includes:

1. LOITER flight-mode request and confirmation.
2. Throttle-input safeguard.
3. RC7 Precision Loiter activation.
4. Effective RC-channel readback.
5. Override attribution using SITL DataFlash records.
6. Safe release of channel overrides.

The command-verification lifecycle, observation freshness enforcement, and complete perception integration remain scheduled for later development.

**Checkpoint classification:** Synthetic detector operational; orientation-controller SITL flight validated; state transitions reported working after selective integration; position-controller implementation is the next milestone.



# AirByte Robotics 🚁 Development Environment Journal
## Journal checkpoint: December 23, 2026
### **Milestone: Integrated SITL Command Path Validated; Landing and State-Machine Safety Refactor Defined**

**Environment:** WSL2 Ubuntu 22.04, ROS 2 Humble, Gazebo Harmonic, ArduPilot SITL ArduCopter 4.8.0-dev, Python and AirByte DroneKit `modernizeMaster`.

**Objective:** Record the first successful integration of threaded synthetic ArUco perception, the application state machine, Precision Loiter activation verification, yaw controller, and LAND behavior. Review updated software candidates before advancing to digital-twin sensor integration.

### Confirmed achievements

**1. Complete command-level state-machine integration reported successful.**

Reported flight path:

```text
INACTIVE → SEARCHING → POSITION_ALIGN → ORIENTATION_ALIGN
         → PRECISION_DESCENT → MISSION_END
```

ArduPilot/MAVProxy separately reported LOITER, GUIDED, LAND and `MAV_CMD_CONDITION_YAW` acceptance, `RC7: PrecisionLoiter HIGH`, later `LOW`, and eventual disarming. The new uploaded source versions have not yet undergone another recorded SITL flight.

**2. Position-controller Stage 2 verified in SITL.**

Baseline: RC3 = 1000 µs, RC7 = 1000 µs. The controller applied RC3 = 1500 µs and RC7 = 2000 µs. Seventeen `RC_CHANNELS` samples across the approximately five-second verification window reported both requested values. ArduPilot reported Precision Loiter HIGH and then LOW following the GUIDED handoff. Position status: `INPUT_VERIFIED`.

**3. Throttle-override expiration hazard reproduced.**

With `RC_OVERRIDE_TIME=3`, effective RC3 and RC7 reverted from (1500, 2000) to (1000, 1000) between sample times 3.10 s and 3.38 s. The vehicle lost altitude from approximately 3.96 to 2.04 m before the autonomous handoff recovered. With `RC_OVERRIDE_TIME=-1` in controlled SITL testing, those values remained effective and ending altitude was approximately 4.03 m. This does not establish physical safety for unlimited override lifetime.

**4. Orientation controller completed its independent verification.**

MAVProxy recorded an accepted `CONDITION_YAW` command; the Python controller reported vehicle-heading convergence within its configured tolerance/stability window. The synthetic marker's yaw error remained fixed, so no marker-relative convergence was proven.

**5. Producer/consumer threading stable.**

The synthetic detector produced 467 observations over approximately 52.61 seconds at an inter-sample rate of ~10 Hz. Main-thread reads skipped sequence values during blocking controller operations, as expected for a latest-value publisher. The current communication uses DroneKit/MAVLink directly; ROS 2 will enter the perception architecture with simulated sensors and bridges.

### Code review on December 23: new source variants

Reviewed `sitl_testThreadPL(8).py`, `sitl_arucoDetector(8).py`, `sitl_positionController(1).py`, and `sitl_orientationController(1).py`.

**Detector:** Two candidate hybrid strategies for calling `_record_detection()` from `_publish_observation()` were inspected. The active version freezes both statistics and publication after MISSION_END, risking `read_observation(after_sequence=...)` timeouts. The alternate preserves publication while freezing statistics, and is favored for the current state-machine lifecycle. The eventual architecture should expose a detector-local `freeze_stats()` function independent of `PLState`.

**Main application:** The detector constructor no longer accepts `vehicle`, but the main thread still passes it; a local import/construction test reproduced a `TypeError`. The position guard uses `ORIENTATION_TOLERANCE` instead of `POSITION_TOLERANCE`. The synthetic X/Y errors (10.3, 13.6 cm) fail ±5 cm tolerance, and failure handling currently does not enter LAND. Controller failure can still bypass LAND. The new `end_mission` correctly relies on `vehicle.armed == False`, but mode request and disarm timeout ownership need consolidation.

**Flight safety:** Earlier observed `COMPONENT_ARM_DISARM: FAILED` was consistent with a prematurely issued explicit disarm from a relative-height threshold, but the precise source of eventual disarm was not established. Current recommendation is to avoid manual disarm from altitude or a single range sample and instead await ArduPilot-reported disarming after normal LAND.

### The important engineering takeaway

**A completed controller command is not completed target alignment.** Position-controller success means effective RC input was verified. Orientation-controller success means a vehicle heading target was verified. The synthetic observation was still (x=10.3 cm, y=13.6 cm, yaw=−20°), so perception-level alignment remained unverified. Future state changes require a successful controller outcome *and* a fresh observation satisfying target-specific tolerances.

### The important engineering takeaway

**A confirmed mode request is not a confirmed landing.** LAND accepted by ArduPilot, low altitude above home, touchdown confidence, and disarmed state are different observations. Keep explicit timeouts and escalation paths; no forced disarm based only on range.

### The important engineering takeaway

**SITL made the RC3 throttle handoff hazard reproducible.** The original field symptom was reproduced in Test A with three-second override expiration. Test B avoided that particular failure within the five-second interval, but unlimited stale overrides are a separate hazard. This is evidence for the need for a controlled finite-timeout/keepalive and failure-recovery design, not a reason to permanently disable timeouts on the physical aircraft.

### The important engineering takeaway

**Source reading resolves ambiguous APIs.** Inspection of ArduPilot C++ showed that auxiliary function 46 can disable MAVLink RC overrides by actively clearing them. The Python `try/finally` pattern in the controller ensures temporary `RC_CHANNELS` listeners are removed whether `wait()` returns normally or an exception occurs.

### Changes prepared, not yet flight-tested

- Minimal `landing_helpers.py` with `request_land()`, `await_disarm()` and `land_and_wait()`, using `modernizeMaster.wait_for_mode()` and `wait_for()`.
- Five mock tests passed for normal landing, already-LAND, already-disarmed, timeout, and split command/confirmation operations.
- Recommended `ABORT_LAND` state, shared landing operation, and exception-recovery fallback.
- Incremental roadmap to transfer PLState and its helpers from detector to state-machine ownership.

### Next milestones

**M1. Failure recovery and landing-completion policy.** Fix interface mismatch, freeze semantics, and tolerance condition; add failure landing path, bounded disarm wait, and failure-injection tests.

**M2. Controller standardization and command lifecycle.** Generic outcome/status contract for SM, domain-specific evidence retained in logs; record command timing and correlate post-command perception.

**M3. Gazebo/ROS 2 lidar digital twin.** Integrate and verify simulated range/ground-clearance measurements, and distinguish surface distance from relative-home altitude and from landing confirmation.

**M4. Gazebo ArUco marker world and camera.** Bridge camera image and CameraInfo to ROS 2 topics; run OpenCV ArUco perception in a node, then feed the shared observation interface and exercise closed-loop transitions.

**M5. Physical counterpart migration.** Port approved reliability improvements into the physical mission incrementally, with independent preflight and flight-test evidence.

**Checkpoint classification:** Command-level SM integration: **verified by reported SITL logs**. Perception-level target convergence: **deferred**. New source cleanup and safe abort: **reviewed; requires integration and new tests**.







