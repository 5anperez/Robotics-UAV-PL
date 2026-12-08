"""EXPLICIT SITL-ONLY takeoff, yaw, LAND test. Do not use with a real vehicle.

Example from repo root with ~/airbyte/dk/venv activated:
  python simulation/tests/sitl_yaw_smoke.py --sitl-only --connect 127.0.0.1:14550 --yaw 20

Launch ROS 2/Gazebo Iris first. This test commands arm, takeoff, yaw and LAND.
"""
from __future__ import annotations
import argparse
import ipaddress
import logging
import sys
import time
from pathlib import Path

from dronekit import VehicleMode, connect
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'controllers'))
from orientationController import align_orientation_detailed


def wait_until(predicate, timeout_s=30.0, dt=0.25):
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        if predicate():
            return True
        time.sleep(dt)
    return bool(predicate())


def main():
    parser = argparse.ArgumentParser(description='SITL ONLY: arm, takeoff, yaw, land')
    parser.add_argument('--sitl-only', action='store_true', help='required explicit SITL-only acknowledgement')
    parser.add_argument('--connect', default='127.0.0.1:14550')
    parser.add_argument('--yaw', type=float, default=20.0)
    parser.add_argument('--altitude', type=float, default=2.0)
    args = parser.parse_args()
    # Guard against accidentally issuing flight commands through serial/TCP or a remote IP.
    if not args.sitl_only:
        parser.error('Must provide --sitl-only for this flight-command test')
    host, sep, port = args.connect.rpartition(':')
    try:
        ip = ipaddress.ip_address(host)
        if not sep or not ip.is_loopback or not (1 <= int(port) <= 65535):
            raise ValueError
    except ValueError:
        parser.error('--connect must be a loopback UDP endpoint like 127.0.0.1:14550')
    if not 1 <= args.altitude <= 10:
        parser.error('--altitude must be 1..10 m in SITL')
    vehicle = connect(args.connect, wait_ready=True, heartbeat_timeout=30)
    takeoff_started = False
    try:
        print('Connected:', vehicle.version, 'mode:', vehicle.mode.name)
        if not wait_until(lambda: vehicle.is_armable, timeout_s=45):
            raise RuntimeError('SITL not armable; check EKF and initialization')
        vehicle.mode = VehicleMode('GUIDED')
        if not wait_until(lambda: vehicle.mode.name == 'GUIDED', timeout_s=10):
            raise RuntimeError('GUIDED not confirmed')
        vehicle.armed = True
        if not wait_until(lambda: vehicle.armed, timeout_s=15):
            raise RuntimeError('Arming not confirmed')
        print('Armed. Commanding takeoff to', args.altitude, 'm')
        takeoff_started = True
        vehicle.simple_takeoff(args.altitude)
        if not wait_until(lambda: vehicle.location.global_relative_frame.alt >= 0.85 * args.altitude,
                          timeout_s=45):
            raise RuntimeError('Takeoff altitude not reached')
        print('Altitude reached, beginning yaw test')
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
