#!/usr/bin/env bash
set -euo pipefail

# Read-only snapshot of a preexisting ROS 2/Gazebo source workspace.
# Run this from the new Robotics-UAV-PL repository; it DOES NOT modify source repositories.
WS="${1:-$HOME/airbyte/ardu_gz_ws}"
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
OUT="$HERE/env/snapshot"
mkdir -p "$OUT" "$HERE/patches"
[[ -d "$WS/src" ]] || { echo "No workspace src directory: $WS" >&2; exit 1; }
command -v vcs >/dev/null || { echo "vcstool 'vcs' not installed; stop without making changes." >&2; exit 1; }
vcs export --exact "$WS/src" > "$OUT/ardu_gz_ws.repos"
(
  cd "$WS"
  printf 'ROS_DISTRO=%s\nGZ_VERSION=%s\nGZ_SIM_RESOURCE_PATH=%s\nSDF_PATH=%s\nRMW_IMPLEMENTATION=%s\n' \
    "${ROS_DISTRO:-}" "${GZ_VERSION:-}" "${GZ_SIM_RESOURCE_PATH:-}" \
    "${SDF_PATH:-}" "${RMW_IMPLEMENTATION:-}" > "$OUT/environment.txt"
  colcon list --names-only > "$OUT/colcon_packages.txt" 2>/dev/null || true
)
git -C "$WS/src/ardupilot_gz" diff --binary > "$HERE/patches/ardupilot_gz-unstaged.patch"
git -C "$WS/src/ardupilot_gz" diff --cached --binary > "$HERE/patches/ardupilot_gz-staged.patch"
git -C "$WS/src/ardupilot_gz" status --short > "$OUT/ardupilot_gz-status.txt"
dpkg-query -W -f='${binary:Package}\t${Version}\n' > "$OUT/apt-packages.tsv"
uname -a > "$OUT/kernel.txt"
printf 'Snapshot saved to: %s\n' "$OUT"
printf 'IMPORTANT: Untracked files, non-ardupilot_gz dirty repositories, host drivers, firmware, VM state, and secrets are NOT captured by this script.\n'
