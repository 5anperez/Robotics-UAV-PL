# Recover legacy ROS 1 / Gazebo Classic project from VirtualBox OVA

Keep the original `.ova` backed up. DO NOT install the old ROS 1 stack into the working Humble/Harmonic environment.

1. Download the `.ova` from Drive to a Windows folder, visible under `/mnt/c/...` in WSL2.
2. Inspect without extracting: `tar -tf '/mnt/c/Users/.../Downloads/legacy.ova' | head -40`.
3. Make an empty directory: `mkdir -p ~/airbyte/legacy_ova/extracted`.
4. After checking free disk space, extract: `tar -xf '/mnt/c/Users/.../Downloads/legacy.ova' -C ~/airbyte/legacy_ova/extracted`.
5. Inspect resulting `.ovf` and `.vmdk` files. If installed, inspect the disk using `qemu-img info path/to/disk.vmdk`.
6. To read the guest filesystem without VirtualBox (if WSL supports libguestfs/FUSE and the VMDK format), use `mkdir -p ~/airbyte/legacy_ova/mount; guestmount -a path/to/disk.vmdk -i --ro ~/airbyte/legacy_ova/mount`.
7. Find old source files under `~/airbyte/legacy_ova/mount/home` (`find ... -iname '*.world' -o -name 'model.sdf' -o -name '*.launch'`). Copy relevant files out, then `guestunmount ~/airbyte/legacy_ova/mount`.

Possible obstacles: compressed VMDK variants, multi-disk VM, encrypted disk, libguestfs and FUSE availability under WSL2, and insufficient space. If read-only mount fails, inspect/conversion on a separate Linux VM instead of altering the current workspace.

Migration: keep geometry/model concepts; replace Gazebo Classic `gazebo_ros_*` plugins, ROS 1 launch and message APIs with Gazebo Harmonic systems, `ros_gz_bridge`, and ROS 2 launch and interfaces. Compare old and new coordinate frames carefully.
