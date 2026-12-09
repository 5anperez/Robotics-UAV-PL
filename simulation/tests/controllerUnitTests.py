"""
EXPLICIT SITL-ONLY takeoff, yaw, LAND test. Do not use with a real vehicle.

Usage (Launch ROS 2/Gazebo Iris first):
- In terminal 1:
    cd ~/airbyte/ardu_gz_ws
    source /opt/ros/humble/setup.bash
    source ./install/setup.bash
    ros2 launch ardupilot_gz_bringup iris_runway.launch.py
- In terminal 2:
    python controllerUnitTests.py --sitl-only --connect 127.0.0.1:14550 --yaw 20

Note that passing '--sitl-only' is what sets it to true, since we require that acknowledgement. 

NOTE(s):

- Lines 25-26 import the orientation controller. Line 25 puts 'simulation/controllers' at the front of Python's import path so the next line, line 26, can import orientationController. Path(__file__) is this file 'simulation/tests/controllerUnitTests.py'. The '.resolve()' method turns that into an absolute path. Then, '.parents[1]' walks up two directories, from tests/ to simulation/. Appending 'controllers' gives simulation/controllers. sys.path is the list of directories Python searches when you import a module. insert(0, ...) puts that directory first, ahead of the current directory and the standard library paths. The code can then do 'from orientationController import align_orientation_detailed' even though orientationController.py is not inside tests/ and the package is not installed.

- For the argparser within main(), action='store_true' means: omit the flag and the value is False; include it and the value is True.
"""
# from __future__ import annotations
from typing import Callable, Literal
import argparse
import ipaddress
import logging
import sys
import time
from pathlib import Path

from dronekit import VehicleMode, connect
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'controllers'))
from orientationController import align_orientation_detailed


def wait_until(
    predicate: Callable[[], bool], timeout_s: float = 30.0, dt: float = 0.25
) -> bool:
    """
    Wait until a predicate is true or a timeout occurs.

    Args:
        predicate: A function that returns a boolean.
        timeout_s: The maximum time to wait in seconds.
        dt: The time step in seconds.

    Returns:
        True if the predicate is true, False otherwise.
    """
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        if predicate():
            return True
        time.sleep(dt)
    return bool(predicate())
# wait_until()



def main() -> Literal[0, 2]:
    """
    Main entry point
    """
    parser = argparse.ArgumentParser(description='SITL ONLY: arm, takeoff, yaw, land')
    parser.add_argument('--sitl-only', action='store_true', help='required explicit SITL-only acknowledgement')
    parser.add_argument('--connect', default='127.0.0.1:14550')
    parser.add_argument('--yaw', type=float, default=20.0)
    parser.add_argument('--altitude', type=float, default=2.0)
    args = parser.parse_args()

    # Guard against accidentally issuing flight commands through serial/TCP or a remote IP.
    if not args.sitl_only:
        parser.error(message='Must provide --sitl-only for this flight-command test')
    host, sep, port = args.connect.rpartition(':')

    # Validate the ip
    try:
        ip = ipaddress.ip_address(host)
        if not sep or not ip.is_loopback or not (1 <= int(port) <= 65535):
            raise ValueError
    except ValueError:
        parser.error(message='--connect must be a loopback UDP endpoint like 127.0.0.1:14550')

    # Validate the altitude
    if not 1 <= args.altitude <= 10:
        parser.error(message='--altitude must be 1..10 m in SITL')
        
    # Attempt the connection
    vehicle = connect(args.connect, wait_ready=True, heartbeat_timeout=30)
    takeoff_started = False
    
    # Start the mission
    try:
        # Print the initial conditions
        print('Connected!\n', vehicle.version, '\nmode:', vehicle.mode.name)
        if not wait_until(predicate=lambda: vehicle.is_armable, timeout_s=45):
            raise RuntimeError('SITL not armable; check EKF and initialization')

        # Enable GUIDED flightmode
        vehicle.mode = VehicleMode('GUIDED')
        if not wait_until(predicate=lambda: vehicle.mode.name == 'GUIDED', timeout_s=10):
            raise RuntimeError('GUIDED not confirmed')

        # Arm the drone
        vehicle.armed = True
        if not wait_until(predicate=lambda: vehicle.armed, timeout_s=15):
            raise RuntimeError('Arming not confirmed')

        # Start the takeoff process
        print(f'Armed!\nCommanding takeoff to {args.altitude}m...')
        takeoff_started = True
        vehicle.simple_takeoff(alt=args.altitude)
        target_height = (0.85 * args.altitude)
        if not wait_until(
            predicate=lambda: vehicle.location.global_relative_frame.alt >= target_height,
            timeout_s=45
        ):
            raise RuntimeError('Takeoff altitude not reached')

        # Test the new method
        print('Altitude reached!\nBeginning yaw test now...')
        result = align_orientation_detailed(vehicle, args.yaw, stable_for_s=0.8)
        print('Yaw outcome:', result)
        return 0 if result.success else 2

    finally:
        # Only after this program has started commanding flight; never force-disarm aloft.
        if takeoff_started and vehicle.armed:
            print('Requesting LAND; monitor simulator until disarmed')
            vehicle.mode = VehicleMode('LAND')
            wait_until(lambda: vehicle.mode.name == 'LAND', timeout_s=10)
            wait_until(lambda: not vehicle.armed, timeout_s=90)
        vehicle.close()


if __name__ == '__main__':
    logging.basicConfig(level=logging.INFO, format='%(asctime)s %(levelname)s %(message)s')
    raise SystemExit(main())
