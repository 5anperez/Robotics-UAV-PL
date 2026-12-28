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
from dronekit import Vehicle, connect, APIException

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
from sitl_orientationController import _align_orientation
from sitl_positionController import _align_position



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



# def end_mission(vehicle: Vehicle, detector: SITLArucoDetector, landed_height: float) -> bool:
#     """
#     Current ordering:
#     1. stop counting
#     2. stop detector
#     3. disarm the vehicle
#     4. join the threads
#     5. stop camera
#     6. report/print the success rate
#     7. close vehicle
#     8. write final log records
#     9. stop logging listener
#     10. shut down logging

#     This method handles 1-3, while 4-6 is handled by the detector.close() method in the finally-block, and the rest, e.g., 7-10, are handled in main().
#     """
#     # NOTE Q: WILL THIS SHORT CIRCUIT IF NOT IN LAND MODE, OR WILL THE PYTHON INTERPRETOR STILL CHECK THE RANGEFINDER DISTANCE?
#     landed = (
#         (vehicle.mode.name == LAND_FM) and
#         (vehicle.location.global_relative_frame.alt <= landed_height)
#     )

#     # End the mission when the drone is in land flight mode and it is on the ground
#     if landed:
#         # detector.set_PLState(new_state=PLState.MISSION_END)     # freeze stats (false misses)
#         detector.stop()                                         # stop image processing
#         vehicle.disarm(wait=True, timeout=15)                   # disarm the drone

#         print('-' * PRINT_WIDTH)
#         print("\nThe drone should now be disarmed!\n")
#         print('-' * PRINT_WIDTH)
#         # time.sleep(5)
#         print('-' * PRINT_WIDTH)
#         print("\nEnding the mission now...\n")
#         print('-' * PRINT_WIDTH)
#         logger.debug(msg="The drone should now be disarmed!")
#         logger.debug(msg="Ending the mission now...")
#         return True
#     # O/w, continue
#     return False
# # end_mission()

def end_mission(vehicle: Vehicle, detector: SITLArucoDetector) -> bool:
    """
    A SITL specific version of the PL 'end mission' method, which is used for our naive testing, where no rangefinder is used to detect the landing state manually for freezing the statstics count, e.g., false negative counting
    
    Args:
        `vehicle` (`Vehicle`): the current SITL copter instance
        `detector` (`SITLArucoDetector`): a synthetic perception solution for testing

    Returns:
        bool: `True` when the mission is ending and in the correct state
        
    ---
    
    📝 NOTE: 
    The key change is that MISSION_END completion is based on an observed disarmed state rather than an estimated height followed by a forced disarm request.
    """

    if detector.get_PLState() != PLState.MISSION_END:
        return False

    if vehicle.armed:
        return False

    detector.stop()

    print("\nArduPilot reports disarmed.")
    print("Ending the mission now...")

    return True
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
    POSITION_TOLERANCE = 5
    ORIENTATION_TOLERANCE = 5

    synthetic_marker_small = ArucoMarker(markerId=6, sizeCm=4.67)
    # synthetic_marker_big = ArucoMarker(markerId=27, sizeCm=40)

    # Create the synthetic input scenario
    sObservation = SyntheticObservation(
        detected=True,
        marker_id=synthetic_marker_small.markerId,
        x_error_cm=10.3,
        y_error_cm=13.6,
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
    position_attempted = False
    last_seq: int | None = None
    idx = 0

    try:
        # While not ∈ LAND flight mode
        while not end_mission(vehicle, detector):
            idx += 1
            print(f"\n--- Observation {idx} ---")

            # Monitor the detector thread
            if not detector.is_running():
                raise RuntimeError("Aruco detector thread stopped!")

            # Begin searching for the ArUco marker
            if detector.get_PLState() == PLState.INACTIVE:
                detector.set_PLState(new_state=PLState.SEARCHING)

            # Extract the current pose error from the newest observation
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

                # Begin aligning position once a pose error is available
                detector.set_PLState(new_state=PLState.POSITION_ALIGN)
                continue

            # STATE 2: align position
            if detector.get_PLState() == PLState.POSITION_ALIGN:
                if position_attempted:
                    raise RuntimeError("POSITION_ALIGN test must not repeat")
                position_attempted = True
                
                # Execute a 2-layer state-transition authorization policy  
                command_verified = align_position(vehicle=vehicle, detector=detector, x_in=x, y_in=y)
                position_verified = (
                    abs(observation.x_error) <= ORIENTATION_TOLERANCE and
                    abs(observation.y_error) <= ORIENTATION_TOLERANCE
                )
                if command_verified and position_verified:
                    detector.set_PLState(new_state=PLState.ORIENTATION_ALIGN)
                sleep(15)
                continue

            # STATE 3: Orientation alignment
            if detector.get_PLState() == PLState.ORIENTATION_ALIGN:
                align_orientation(vehicle=vehicle, detector=detector, yaw_in=yaw)
                sleep(15)
                continue

            # State 4: PL (no precision yet, just land)
            if detector.get_PLState() == PLState.PRECISION_DESCENT:
                print('Requesting LAND; monitor simulator until disarmed')
                vehicle.wait_for_mode(mode=LAND_FM, timeout=10)
                
                # NOTE THAT ONCE WE ADD THE LIDAR, THEN THIS STS WILL GO WITHIN END_MISSION() OG VERSION!
                detector.set_PLState(new_state=PLState.MISSION_END)
                continue

            if detector.get_PLState() == PLState.MISSION_END:
                print("\nLanding...")
                # NOTE THAT I ADDED THIS TO DAMPEN THE EXCESSIVE TERMINAL PRINTS!
                # NOTE ALSO THAT OUR OG BEHAVIOR WAS DETECT.STOP->VEHICLE.DISARM, BUT NOW IT IS VEHICLE.DISARM->DETECT.STOP
                vehicle.wait_for(
                    condition=lambda: not vehicle.armed,
                    timeout=90,
                    errmsg="LAND did not conclude in disarm"
                )
                continue

    finally:
        detector.close()

    return None
# precision_landing()



def align_position(
    vehicle: Vehicle, detector: SITLArucoDetector, x_in: float, y_in: float
) -> bool:
    """
    ---
    The confidence/reliability gate:
    ```m
    SEARCHING
        │
        │ last 20 scored observations exist
        │ AND
        │ at least 18 were successful
        │
        ▼
    POSITION_ALIGN
    ```
    ---
    The mechanics:
    ```m
    set state = `POSITION_ALIGN`
            ↓
    ArucoDetector continuously emits `LANDING_TARGET`
            +
    `enable_precision_loiter()`
            ↓
    ArduPilot uses those target measurements to center itself
    ```
    ---
    """
    # Enable LOITER flight mode, then enable precision loiter to align laterally
    print("\nAligning position now...\n")
    successful = _align_position(vehicle=vehicle, x=x_in, y=y_in)
    
    # Log/print the outcome
    if successful:
        print("\nUAV position alignment verified!\n")
        # detector.set_PLState(new_state=PLState.ORIENTATION_ALIGN)
    else:
        print("Alignment failed. Check log...")
        # detector.set_PLState(new_state=PLState.MISSION_END)

    return successful
# align_position()



def align_orientation(
    vehicle: Vehicle, detector: SITLArucoDetector, yaw_in: float
) -> None:
    """
    Align the drone's orientation via yaw movement command
    
    TODO:
    - WHAT INFO DOES THE SM NEED FROM THE DETAILS?
    """
    # Enable GUIDED flight mode, then send a MAVLink yaw command to align heading
    print("\nAligning orientation now...\n")
    successful = _align_orientation(
        vehicle=vehicle,
        yaw_deg=yaw_in
    )

    if successful:
        print("\nUAV heading alignment verified!\n")
        detector.set_PLState(new_state=PLState.PRECISION_DESCENT)
    else:
        print("Alignment failed. Check log...")
        detector.set_PLState(new_state=PLState.MISSION_END)

    # analyze the success rate
    return None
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



def main(argv: Sequence[str] | None = None) -> int:
    """
    Tests a precision landing using an
    ArUco Marker as guidance.

    1. I manuallly hover and enable loiter or alt hold
    2. 
    """
    args = parse_args(argv=argv)
    target_altitude = 4
    set_new_timer = False
    perc_loiter_configured = False
    vehicle = None

    try:        # the PL mission, o/w, catch the mission error
        try:    # to connect, o/w, catch the connect error
            print("\nBeginning precision-landing test...\n")
            print("\nPlease make sure the drone is ∈ a static & stable hover....!\n")

            # Connect to the drone
            vehicle = init_drone()
            
            # Reset the rc7 option for testing purposes
            # vehicle.parameters.set('rc7_option', 40, 3, True)
            
            # Disable the rc override timer (SITL-Only action)
            set_new_timer = vehicle.parameters.set(
                name='rc_override_time', value=-1.0, retries=3, wait_ready=True
            )
            if not set_new_timer:
                raise RuntimeError("The new timer was never set")

            # Configure Precision Loiter AUX function.
            perc_loiter_configured = vehicle.parameters.set(
                name='rc7_option', value=39, retries=3, wait_ready=True
            )
            if not perc_loiter_configured:
                raise RuntimeError("Unable to confirm RC7_OPTION configuration")

            # Print these params for testing purposes
            # print("RC7_OPTION:", vehicle.parameters.get(name="RC7_OPTION"))
            # print("RC_OVERRIDE_TIME:", vehicle.parameters.get(name="RC_OVERRIDE_TIME"))
            # print("RC_OPTIONS:", vehicle.parameters.get(name="RC_OPTIONS"))

            # Early land and terminate in the case when the pl method fails while testing
            if vehicle.armed:
                vehicle.wait_for_mode(mode=LAND_FM, timeout=30)
                vehicle.wait_for(
                    condition=lambda: not vehicle.armed, timeout=90, errmsg="LAND did not conclude in disarm!"
                )
                return 0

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
                print('\nSITL - ', vehicle.version, '\nFlight Mode:', vehicle.mode.name)
                vehicle.wait_for_armable(timeout=45)

                # Enable GUIDED flightmode
                vehicle.wait_for_mode(mode=GUIDED_FM, timeout=10)

                # Arm the drone
                vehicle.arm(wait=True, timeout=15)

                # Start the takeoff process
                print(
                    f'The copter is now armed!\nCommanding takeoff to {target_altitude}m...'
                )
                vehicle.wait_simple_takeoff(alt=target_altitude, epsilon=0.15, timeout=45)
                print(f"Current altitude: {vehicle.location.global_relative_frame.alt}")

                print('Altitude reached!\nBeginning test now...')
                precision_landing(vehicle=vehicle)

            finally:
                # Only after this program has started commanding flight; never force-disarm aloft.
                vehicle.wait_for(
                    condition=lambda: not vehicle.armed, timeout=90, errmsg="LAND did not conclude in disarm!"
                )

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
























