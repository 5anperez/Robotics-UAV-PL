"""
A SITL-threaded version of the PL state machine, used to debug and as a rough copy of the final PL version.

`SITLArucoDetector` answers:
What have I observed?

`SITLtestThreadPL` answers:
Is that good enough to move the aircraft into the next state?
"""



# Python imports
import argparse
import sys
from time import monotonic, sleep
from collections.abc import Sequence, Callable
import logging
from pathlib import Path

# Autopilot imports
from dronekit import Vehicle, connect, APIException, VehicleMode

# Aux imports
from sitl_arucoDetector import (
    ArucoMarker,
    ArucoObservation,
    SITLArucoDetector,
    SyntheticObservation,
    DetectionStats,
    PLState,
)

sys.path.insert(0, str(Path(__file__).resolve().parents[0] / 'controllers'))
from orientationController import _align_orientation



# Top-level logging setup
logger = logging.getLogger(name=__name__)
PRINT_WIDTH = 30

# Communication connection to SITL
DRONE_COM_PORT = '127.0.0.1:14550'


# NOTE: SHOULD I MAKE THIS A DICT OR MAP?? SINCE ARDUPILOT ACCEPTS NUMBERS, THEN ENUM DICT WOULD WORK... THIS WAY, YOU COMPARE NUMBERS NOT STRINGS????
# Suite of ArduPilot Flight Modes
STAB_FM = "STABILIZE"       # 0
ALTHOLD_FM = "ALT_HOLD"     # 2
LOITER_FM = "LOITER"        # 5
LAND_FM = "LAND"            # 9
GUIDED_FM = "GUIDED"        # 4
RTL_FM = "RTL"              # 6


# To send a velocity command, use this bitmask.
# note that it enables yaw rotation, but at 0.
VELOCITY_BITMASK = 0b010111000111



# NOTE: In init, we have maxlen=20 for our detect_window, but we also declare confidence/reliability gate constants within testThreadPL's authorize_position_alignment method, so if you wanna change the window size, you have to update both,
# The confidence/reliability gate constants
SEARCH_MIN_SAMPLES = 150
SEARCH_MIN_SUCCESS_RATE = 0.90



def authorize_position_alignment(stats: DetectionStats) -> bool:
    """
    This is intentionally a pure function that analyzes the detector stats and then produces a vision-health signal.
    """
    # Did we get the target number of samples?
    if stats.window_samples < SEARCH_MIN_SAMPLES:
        return False

    if stats.rolling_success_rate is None:
        return False

    return stats.rolling_success_rate >= SEARCH_MIN_SUCCESS_RATE
# authorize_position_alignment()



def init_drone() -> Vehicle:
    """
    Returns a vehicle object that represents the drone and establishes the connection. I.e., initializes the SITL copter instance.
    """
    vehicle = connect(ip=DRONE_COM_PORT, wait_ready=True)
    print('-' * PRINT_WIDTH)
    print("\nConnected to vehicle!\n")
    print('-' * PRINT_WIDTH)
    logger.debug(msg="Connected to vehicle!")
    return vehicle
# init_drone()



def end_mission(vehicle: Vehicle, detector: SITLArucoDetector, landed_height: float) -> bool:
    """
    Current ordering:
    1. stop counting
    2. stop detector
    3. disarm the vehicle
    4. join the threads
    5. stop camera
    6. report/print the success rate
    7. close vehicle
    8. write final log records
    9. stop logging listener
    10. shut down logging

    This method handles 1-3, while 4-6 is handled by the detector.close() method in the finally-block, and the rest, e.g., 7-10, are handled in main().
    """
    # NOTE Q: WILL THIS SHORT CIRCUIT IF NOT IN LAND MODE, OR WILL THE PYTHON INTERPRETOR STILL CHECK THE RANGEFINDER DISTANCE?
    landed = (
        (vehicle.mode.name == LAND_FM) and
        (vehicle.location.global_relative_frame.alt <= landed_height)
    )

    # End the mission when the drone is in land flight mode and it is on the ground
    if landed:
        # detector.set_PLState(new_state=PLState.MISSION_END)     # freeze stats (false misses)
        detector.stop()                                         # stop image processing
        vehicle.disarm(wait=True, timeout=15)                   # disarm the drone

        print('-' * PRINT_WIDTH)
        print("\nThe drone should now be disarmed!\n")
        print('-' * PRINT_WIDTH)
        # time.sleep(5)
        print('-' * PRINT_WIDTH)
        print("\nEnding the mission now...\n")
        print('-' * PRINT_WIDTH)
        logger.debug(msg="The drone should now be disarmed!")
        logger.debug(msg="Ending the mission now...")
        return True
    # O/w, continue
    return False
# end_mission()



def print_observation(observation: ArucoObservation) -> None:
    """Display one atomic snapshot of pose, marker, timing, and stats."""
    print(f"Detected status: {observation.detected}")
    print(f"Marker ID: {observation.marker_id}, size: {observation.marker.sizeCm} cm")
    print(
        f"Pose error: x={observation.x_error} cm, "
        f"y={observation.y_error} cm, yaw={observation.yaw_error}°"
    )
    print(f"Detected at monotonic t={observation.timestamp:.6f}")
    print(f"Observation ID: {observation.sequence}")
    print(
        f"Detection stats (same sample): {observation.stats.found_count}/"
        f"{observation.stats.scored_runs} found, "
        f"rolling={observation.stats.rolling_success_rate!r}"
    )
    return None
# print_observation()



def precision_landing(vehicle: Vehicle | None) -> None:
    """
    • The precision landing state sequence is as follows: 

        POSITION_ALIGN
            → LOITER + Precision Loiter

        ORIENTATION_ALIGN
            → GUIDED + CONDITION_YAW

        PRECISION_DESCENT
            → LAND + LANDING_TARGET


    • The mission behavior is as follows:

        touchdown detected
                ↓
        MISSION_END set
                ↓
        statistics frozen
                ↓
        stop event set
                ↓
        detector exits
                ↓
        finally joins thread and releases camera
    """
    # To auto-disarm
    LANDED_HEIGHT = 0.5 # ∈ meters

    # Thresholds for the pose error
    MIN_POSITION_ERROR = -5
    MAX_POSITION_ERROR = 5
    MAX_ORIENTATION_ERROR = 5
    MIN_ORIENTATION_ERROR = -5

    synthetic_marker_small = ArucoMarker(markerId=6, sizeCm=4.67)
    # synthetic_marker_big = ArucoMarker(markerId=27, sizeCm=40)

    # Create the synthetic input scenario
    sObservation = SyntheticObservation(
        detected=True,
        marker_id=synthetic_marker_small.markerId,
        x_error_cm=0.0,
        y_error_cm=0.0,
        yaw_error=-20.0,
        sequence=1,
        timestamp=monotonic(),
    )

    # Inject the synthetic scenario into the detector thread
    detector = SITLArucoDetector(
        vehicle=vehicle,
        current_marker=synthetic_marker_small,
        inputs=sObservation,
        publish_rate_hz=10.0,
    )

    # Start the detection loop
    detector.start()
    last_seq: int | None = None
    samples = 4
    idx = 0

    try:
        # While not ∈ LAND flight mode
        while not end_mission(vehicle, detector, landed_height=LANDED_HEIGHT):
            idx += 1
            print(f"\n--- Observation {idx}/{samples} ---")

            # Monitor the detector thread
            if not detector.is_running():
                raise RuntimeError("Aruco detector thread stopped!")

            # Begin searching for the ArUco marker
            if detector.get_PLState() == PLState.INACTIVE:
                detector.set_PLState(new_state=PLState.SEARCHING)

            # Extract the current pose error from the observation
            observation = detector.read_observation(after_sequence=last_seq, timeout_s=3.0)
            print_observation(observation)
            last_seq = observation.sequence
            x, y, yaw = observation.x_error, observation.y_error, observation.yaw_error

            # STATE 1: Searching.
            if detector.get_PLState() == PLState.SEARCHING:
                # Let the detector populate the error components
                if not observation.detected or x is None or y is None or yaw is None:
                    print("\n* Observations are not populated yet...\n")
                    continue

                # Begin aligning orientation once a pose error is available
                detector.set_PLState(new_state=PLState.ORIENTATION_ALIGN)
                continue

            # STATE 2: align position
            if detector.get_PLState() == PLState.POSITION_ALIGN:
                continue

            # STATE 3: Orientation alignment
            if detector.get_PLState() == PLState.ORIENTATION_ALIGN:
                successful = _align_orientation(
                    vehicle=vehicle,
                    yaw_deg=yaw
                )

                if successful:
                    print("Vehicle heading alignment verified!")
                    detector.set_PLState(PLState.PRECISION_DESCENT)
                else:
                    print("Alignment failed. Check log...")
                    detector.set_PLState(PLState.MISSION_END)
                continue

            # State 4: PL (no precision yet, just land)
            if detector.get_PLState() == PLState.PRECISION_DESCENT:
                print('Requesting LAND; monitor simulator until disarmed')
                vehicle.mode = VehicleMode('LAND')
                _wait_until(predicate=lambda: vehicle.mode.name == 'LAND', timeout_s=10)
                detector.set_PLState(PLState.MISSION_END)
                continue

            if detector.get_PLState() == PLState.MISSION_END:
                print("\nLanding...")
                continue

    finally:
        detector.close()

    return None
# precision_landing()



def align_position(vehicle: Vehicle, x: float, y: float) -> None:
    """
    The confidence/reliability gate:
    SEARCHING
        │
        │ last 20 scored observations exist
        │ AND
        │ at least 18 were successful
        │
        ▼
    POSITION_ALIGN

    The mechanics:
    set state = `POSITION_ALIGN`
            ↓
    ArucoDetector continuously emits `LANDING_TARGET`
            +
    `enable_precision_loiter()`
            ↓
    ArduPilot uses those target measurements to center itself
    """
    # Enable LOITER flight mode
    # Enable precision loiter to align laterally
    print("\nAligning position now...\n")

    # analyze the success rate
    print("Reached target position!")

    # Disable precision loiter
# align_position()



def align_orientation(vehicle: Vehicle, z: float) -> None:
    # Enable GUIDED flight mode
    # Send MAVLink yaw command to align heading
    print("\nAligning orientation now...\n")

    # analyze the success rate
    print("Reached target orientation!")
# align_orientation()




# TODO: ADD COMMENT FOR ALL THIS NEW STUFF!!
def parse_args(argv: Sequence[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Precision landing (SITL-threaded version) tester",
        # Display the default values for the arguments in the help message.
        formatter_class=argparse.ArgumentDefaultsHelpFormatter
    )
    parser.add_argument(
        "--connect", dest="conn", default="/dev/ttyAMA0", 
        help="Connection string, e.g., /dev/ttyAMA0 or udp:127.0.0.1:14550"
    )
    parser.add_argument(
        "--baud", dest="baud", type=int, default=921600, 
        help="Baud rate for serial connections"
    )
    parser.add_argument(
        "--sitl", dest="sitl", type=bool, default=False, 
        help="Whether to use/connect to SITL"
    )
    parser.add_argument(
        "--debug", dest="debug", type=bool, default=False, 
        help="Whether to enable the DEBUG mode"
    )
    return parser.parse_args(argv)
# parse_args()




def _wait_until(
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
    deadline = monotonic() + timeout_s
    while monotonic() < deadline:
        if predicate():
            return True
        sleep(dt)
    return bool(predicate())
# wait_until()








def main(argv: Sequence[str] | None = None) -> int:
    """
    Tests a precision landing using an
    ArUco Marker as guidance.

    1. I manuallly hover and enable loiter or alt hold
    2. 
    """
    args = parse_args(argv=argv)
    target_altitude = 4
    vehicle = None

    try:        # the PL mission, o/w, catch the mission error
        try:    # to connect, o/w, catch the connect error
            print("\nBeginning precision-landing test...\n")
            print("\nPlease make sure the drone is ∈ a static & stable hover....!\n")

            # Connect to the drone
            vehicle = init_drone()

        # Connection-specific exception handling.
        # Bad TCP or TTY connections
        except OSError as exc:
            raise RuntimeError(f"Could not connect to the Flight-Controller: {exc}") from exc
        # API Errors
        except APIException:
            logger.exception("DroneKit connection timed out!")
            sys.exit(1)
        # Other errors
        except Exception as ex:
            logger.exception("Unexpected error while connecting: %s", ex)
            sys.exit(1)
        # This block executes only when init_drone() succeeds.
        else: # attempt to execute the PL mission
            try:
                # Print the initial conditions
                # print('\nSITL - ', vehicle.version, '\nFlight Mode:', vehicle.mode.name)
                # if not _wait_until(predicate=lambda: vehicle.is_armable, timeout_s=45):
                #     raise RuntimeError('SITL not armable; check EKF and initialization')

                # # Enable GUIDED flightmode
                # vehicle.mode = VehicleMode(name='GUIDED')
                # if not _wait_until(predicate=lambda: vehicle.mode.name == 'GUIDED', timeout_s=10):
                #     raise RuntimeError('GUIDED not confirmed')

                # # Arm the drone
                # vehicle.armed = True
                # if not _wait_until(predicate=lambda: vehicle.armed, timeout_s=15):
                #     raise RuntimeError('Arming not confirmed')
                
                # Print the initial conditions
                print('\nSITL - ', vehicle.version, '\nFlight Mode:', vehicle.mode.name)
                vehicle.wait_for_armable(timeout=45)
                
                # Enable GUIDED flightmode
                vehicle.wait_for_mode(mode="GUIDED", timeout=10)
                
                # Arm the drone
                vehicle.arm(wait=True, timeout=15)

                # # Start the takeoff process
                # print(f'The copter is now armed!\nCommanding takeoff to {target_altitude}m...')
                # vehicle.simple_takeoff(alt=target_altitude)
                # target_height = (0.85 * target_altitude)
                # if not _wait_until(
                #     predicate=lambda: vehicle.location.global_relative_frame.alt >= target_height,
                #     timeout_s=45
                # ):
                #     raise RuntimeError('Takeoff altitude not reached')
                
                # Start the takeoff process
                print(
                    f'The copter is now armed!\nCommanding takeoff to {target_altitude}m...'
                )
                vehicle.wait_simple_takeoff(alt=target_altitude, epsilon=0.15, timeout=45)

                print('Altitude reached!\nBeginning test now...')
                precision_landing(vehicle=vehicle)

            finally:
                # Only after this program has started commanding flight; never force-disarm aloft.
                _wait_until(predicate=lambda: not vehicle.armed, timeout_s=90)

    # Mission-specific exception handling.
    except KeyboardInterrupt:
        logger.warning("Interrupted by operator")
        return 130

    except Exception as ex:
        # Errors from config_PL_params(), precision_landing(), etc.
        logger.exception("Precision-landing mission failed: %s", ex)
        return 1

    finally:
        if vehicle is not None:
            try:
                vehicle.close()
                print("\nVehicle connection closed\n")
            except Exception:
                logger.exception("Failed to close vehicle connection")

        print("\nLogging shutdown\n")
        logging.shutdown()
# main()



# Name-Main (Main Guard): Main entry point.
if __name__ == "__main__":
    raise SystemExit(main())
























