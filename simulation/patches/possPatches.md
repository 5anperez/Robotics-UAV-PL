# Possible Patches: 


## **docs: Fix ROS 2 Gazebo application package name**

### Summary

Correct the package name in the ROS 2 Gazebo integration guide's `colcon test` command.

The documentation currently references `ardupilot_gz_applications`, but the package provided by the `ardupilot_gz` repository is named `ardupilot_gz_application`.

### Changes

- Replace `ardupilot_gz_applications` with `ardupilot_gz_application` in `dev/source/docs/ros2-gazebo.rst`.

### Validation

- Verified the package name against the upstream `ardupilot_gz` repository.
- Confirmed package discovery using `colcon list` in a ROS 2 Humble workspace.









## **next**





















































