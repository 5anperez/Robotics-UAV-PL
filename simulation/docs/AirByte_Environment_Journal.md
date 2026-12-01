# AirByte Robotics 🚁 Development Environment Journal

## 2026-11-15 | Python/NumPy dependency audit: decision checkpoint

**Project objective:** Continue bringing up ArduPilot SITL + ROS 2 Humble + Gazebo Harmonic in WSL2 Ubuntu 22.04 using the new `~/airbyte/ardu_gz_ws` workspace while preserving the working `~/airbyte/ardu_ws` baseline. This investigation is **paused intentionally** after identifying and isolating the immediate DDS test-collection problem.

### Decision (2026-11-15)

**Keep user-site NumPy 2.2.6 for now.** Use `PYTHONNOUSERSITE=1` on the targeted DDS-test invocation rather than uninstalling NumPy. Rationale: disabling the user site has already been shown to restore a compatible NumPy/SciPy import; it changes no installed packages and is scoped to the test command. By contrast, removal would leave several installed user-site packages with unsatisfied declared NumPy requirements. The ROS/Gazebo integration is the immediate priority. A full dependency cleanup is deferred until simulation milestones are complete.

This decision is **about risk and development velocity**, not a claim that all DDS tests already pass in `ardu_gz_ws`.

### Confirmed evidence and observations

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

### Important reasoning / resolved misconceptions

- Distinct **installation directories** do not imply distinct **runtime import environments**. ROS packages need not be installed to `~/.local` in order to import dependencies from it; this happened in the DDS collection failure. Removing NumPy from user-site should not directly erase files under `/opt/ros/humble` or `~/airbyte/ardu_gz_ws/install`, but it changes imports and may violate other Python packages' requirements.
- A directory under `~/.local` generally indicates an installation performed by pip or another user-level installer, either explicitly or as a transitive dependency. It does not establish which command or application caused it.
- Bash `~` expands at the beginning of an **unquoted** word, e.g. `~/airbyte/dk/venv/bin/python`; inside quotes (or escaped), `~` is literal. Use `"$HOME/airbyte/dk/venv/bin/python"` for a safely quoted absolute path.
- Duplicate copies of libraries across APT, per-user installations and venvs are normal; they can be necessary for version compatibility, but duplicate directories do not guarantee compatible imports.

### Immediate next action: targeted DDS regression test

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

### Deferred backlog (do not block simulation milestone)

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






### Journal checkpoint: November 15, 2026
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
**Milestone: DDS integration failure mechanism confirmed**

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








## Journal checkpoint: November 16, 2026 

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






## Journal checkpoint: November 16, 2026  
**AirByte ROS 2 / ArduPilot: Full Test Suite Results**

**All tests passed!** 🎉 The latest log confirms that the `ardu_gz_ws` workspace successfully completed its full ROS 2 test suite, including the previously failing DDS integration tests and the Cppcheck tests that had been skipped.

This is a major milestone in our transition toward Gazebo Harmonic simulation.

**Cppcheck override: Successful**
This confirms that enabling:

```
AMENT_CPPCHECK_ALLOW_SLOW_VERSIONS=1
```

allowed the checks to run instead of being bypassed by the Cppcheck version restriction.

Cppcheck reported no problems in the generated code it examined. This does not prove the entire ArduPilot C++ codebase is defect-free, but it completes the validation we intended for `ardupilot_msgs`.

**What fixed the previous failures?**

Our investigation identified two related but distinct Python dependency problems.

Initially, user-site NumPy 2.2.6 conflicted with system SciPy 1.8.0, preventing DDS test collection.

We first worked around that with:

```
PYTHONNOUSERSITE=1
```

However, that also hid user-site `pymavlink`, preventing MAVProxy from starting and causing DDS integration failures.

The successful solution was:

```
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


**Where we stand**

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

```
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

**Updated milestone sequence**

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

**Gazebo repository import: Successful ✅** 

**Updated engineering checkpoint**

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

**Gazebo Harmonic APT audit: Looking good ✅**

**The following results confirm that the OSRF APT repository is already configured and Gazebo Harmonic is installed.**

I've also successfully imported the Gazebo source repositories, and colcon can discover `ardupilot_gz_bringup`.

There is one detail worth checking before proceeding with `rosdep`: my package list includes `gazebo11`, but it has no version number. That does **not necessarily mean Gazebo Classic 11 is installed**.

## **1. What the inspection confirms**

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

**Gazebo repository and binary installation verified**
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

**Current milestone assessment**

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

**Engineering checkpoint**

Our environment audit now establishes that the existing Gazebo installation is reusable. We do not need to add a duplicate OSRF repository, install Harmonic again, or remove the older Ignition libraries.

**The next logical action is to install `00-gazebo.list`, update rosdep, and examine the simulated dependency installation.**

One remaining caution: do not interpret an old keyring timestamp as an expired signing key. I'll verify its validity directly rather than modifying a functioning package configuration on suspicion alone.

I'm getting closer to building the Gazebo integration. And, remarkably, I've managed to avoid reinstalling half of Ubuntu in the process. 🔧

**The dependency plan flow chart:**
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
**Dependency audit: Steps 1–6 look satisfactory ✅**

**Results**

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

```
0 upgraded, 28 newly installed, 0 to remove and 307 not upgraded.
```

That tells us the APT resolver can satisfy the proposed installation **without replacing any currently installed packages**, according to the current package database.

The additional 16 packages are transitive dependencies of the 12 packages requested by rosdep.

Also, your `rosdep check` reporting missing dependencies is not a test failure. Identifying what's missing is precisely its job at this stage.

**Final go/no-go assessment**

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









































