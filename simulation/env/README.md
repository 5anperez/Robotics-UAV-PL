# Environment reproducibility strategy

The repository is a *recipe and record*, NOT a complete copy of Ubuntu, WSL2, NVIDIA drivers, ROS 2, Gazebo, or ArduPilot.

Use `scripts/snapshot_workspace.sh` to record exact Git refs via vcstool, paths (especially `SDF_PATH` and `GZ_SIM_RESOURCE_PATH`), package versions and local `ardupilot_gz` patches. Inspect the outputs before commit. This does not capture untracked files or other upstream source modifications; check all repos with `vcs status src` and take additional patches as needed.

Restore on a clean machine by installing documented OS/ROS/Gazebo/driver versions, importing repository manifest via `vcs import src < simulation/env/ardu_gz_ws.repos`, replaying consciously reviewed local patches, resolving dependencies, building with `colcon`, exporting the known resource paths, then executing an Iris startup/flight smoke test.

Keep large logs, `.ova`/`.vmdk`, model downloads, build/install directories and sensitive credentials out of Git. Use backed-up disk/WSL exports when a bit-for-bit machine recovery is required. Git saves *source history*, not the entire machine state.
