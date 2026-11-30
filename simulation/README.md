# AirByte PL Sim (starter scaffold)

A version-controlled home for AirByte's ROS 2 Humble + Gazebo Harmonic PL sm, adapters, experiments, and reproducibility records. Created 2026-11-24 as a **design proposal**, not an implementation.

- See `docs/pl-sm-v0.1.md` for initial states, sts, guards and tests.
- See `docs/pl-sm-flow.mmd` for the Mermaid flowchart (paste into GitHub Markdown or the Mermaid Live Editor).
- See `env/README.md` for workspace snapshots and recovery workflow.
- See `docs/legacy-ova-recovery.md` for read-only extraction of the ROS 1 VM.
- Run `scripts/snapshot_workspace.sh ~/airbyte/ardu_gz_ws` from a terminal where your working ROS/Gazebo environment is sourced.

This repository should be created separate from upstream `ardupilot`, `ardupilot_gz`, `ardupilot_gazebo`, etc. Never commit these existing clone directories as nested copies.
