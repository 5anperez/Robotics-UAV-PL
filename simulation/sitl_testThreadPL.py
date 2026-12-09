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
import time
from collections.abc import Sequence
import logging
from pathlib import Path


# Autopilot imports
from dronekit import Vehicle, connect, APIException

# Aux imports
from sitl_arucoDetector import SITLArucoDetector, PLState, DetectionStats
from pl_logging import start_logging



# Top-level logging setup
logger = logging.getLogger(name=__name__)
# ui_logger = logging.getLogger("pl.ui")
# UI_TXT_SEPERATOR_WIDTH = 30
# ui_txt_seperator = '-' * UI_TXT_SEPERATOR_WIDTH

PRINT_WIDTH = 30

# TESTPL_MODE = False
TESTPL_MODE = True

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

# To get ground distance in meters, multiply by this coefficient.
DISTANCE_COEFFICIENT = 1.113195e5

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
    logger.debug("Connected to vehicle!")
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
        (vehicle.rangefinder.distance <= landed_height)
    )

    # End the mission when the drone is in land flight mode and it is on the ground
    if landed:
        detector.set_PLState(PLState.MISSION_END)     # freeze stats (false misses)
        detector.stop()                                         # stop image processing
        vehicle.disarm(wait=True, timeout=15)                   # disarm the drone

        print('-' * PRINT_WIDTH)
        print("\nThe drone should now be disarmed!\n")
        print('-' * PRINT_WIDTH)
        # time.sleep(5)
        print('-' * PRINT_WIDTH)
        print("\nEnding the mission now...\n")
        print('-' * PRINT_WIDTH)
        logger.debug("The drone should now be disarmed!")
        logger.debug("Ending the mission now...")
        return True
    # O/w, continue
    return False
# end_mission()



def precision_landing(vehicle: Vehicle) -> None:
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
    LANDED_HEIGHT = 0.25 # ∈ meters
    # LANDED_HEIGHT = 0.35 # ∈ meters
    
    # Thresholds for the pose error
    MIN_POSITION_ERROR = -5
    MAX_POSITION_ERROR = 5
    MAX_ORIENTATION_ERROR = 5
    MIN_ORIENTATION_ERROR = -5

    # Start the detection loop
    detector = SITLArucoDetector(vehicle=vehicle)
    detector.start()
    pose_error = None
    LOG_THROTTLE = 60
    last_mode_print = 0.0
    last_search_print = 0.0

    try:
        # While not ∈ LAND flight mode 
        while not end_mission(vehicle, detector, landed_height=LANDED_HEIGHT):
            # NOTE: DOES THE MAIN LOOP NEED TO BE SLOWED DOWN? 
            # IF SO, THEN UNCOMMENT THIS!!!
            # time.sleep(0.01) # 10 millisecs ⇔ (1/0.01) = 100Hz

            # Monitor the detector thread
            if not detector.is_running():
                raise RuntimeError("Aruco detector thread stopped!")

            # Log every minute.
            now = time.monotonic()
            if ((now - last_mode_print) >= LOG_THROTTLE):
                logger.debug(msg="Running ∈ testPL mode...")
                last_mode_print = now
            
            # time.sleep(0.5)

            # Begin searching for the ArUco marker
            detector.set_PLState(PLState.SEARCHING)
            
            # Get the current pose error
            pose_error = detector.subscribe_pose_error_distances()
            x, y, z, yaw = pose_error

            stats = detector.subscribe_detection_stats()
            rate = (
                f"{(stats.rolling_success_rate * 100):.4f}%"
                if stats.rolling_success_rate is not None
                else "N/A"
            )
            # _print_raw_detector_stats(stats)

            # STATE 1: Searching and naive pose validation guard.
            if detector.get_PLState() == PLState.SEARCHING:
                # Let the detector populate the error components
                if x is None or y is None or z is None:
                    # logger.debug("Havent aquired pose error (x,y,z) yet...")
                    # time.sleep(1)
                    continue

                # Confidence/reliability gate
                if not authorize_position_alignment(stats):
                    # Print some diagnostics when below the min rate percentage.
                    # Log the rate every minute.
                    now = time.monotonic()
                    if ((now - last_search_print) >= LOG_THROTTLE):
                        logger.debug(
                            "Searching: %d/%d samples, rolling success = %s ", 
                            stats.window_samples, 
                            SEARCH_MIN_SAMPLES, 
                            rate
                        )
                        last_search_print = now
                    continue

                # TODO: I MIGHT NEED TO THROTTLE THESE AS WELL.... MOST DEFINETLY NEED TO DO THIS ASAP BC IT IS FLOODING YOUR LOG! THIS ONE, AND THE TWO THAT FOLLOW HAVE BEEN FLOODING THE LOG!! THEY PRINTED MORE THAN 1000 TIMES ON ONLY ONE DETECTION!!!
                # Otherwise, enable the position alignment after printing the confirmation
                logger.debug(
                    "Target acquisition confirmed: %f/%f successful detections.", 
                    stats.window_found, 
                    stats.window_samples
                )
                # TODO: THIS NEED TO BE FORMATED BC ITS PRINTING TOO MANY DECIMAL PLACES, RIGHT NOW IT PRINTS: 2026-11-19 18:13:33,961 DEBUG    [MainThread] __main__: Detector has attained a 95.3333% success rate, so preparing for position alignment now...
                # Enable alignment once the pose components are populated and we have certainty.
                # detector.set_PLState(PLState.POSITION_ALIGN)
                logger.debug(
                    "Detector has attained a %s success rate, so preparing for position alignment now...",
                    rate
                )
                logger.debug(detector) # FOR DEBUGGING but when i print it, its not in the right units.
                # time.sleep(20)
                continue

    finally:
        detector.close()

    # NOTE: I GOT AN ERROR SAYING THAT A STOP SIGNAL CANNOT BE SENT/EXECUTED FROM ANOTHER THREAD!!!
    return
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
    print(f"\nAligning position now...\n")

    # analyze the success rate
    print("Reached target position!")
    
    # Disable precision loiter 
# align_position()



def align_orientation(vehicle: Vehicle, z: float):
    # Enable GUIDED flight mode
    # Send MAVLink yaw command to align heading
    print(f"\nAligning orientation now...\n")    

    # analyze the success rate
    print("Reached target orientation!")   
# align_orientation()



# TODO: SETUP AN OBSERVER FOR THESE PARAMS!
def config_PL_params(vehicle: Vehicle) -> None:
    """
    Precision landing parameters.
    """
    vehicle.parameters['PLND_ENABLED'] = 1      # Enable PL
    vehicle.parameters['PLND_TYPE'] = 1         # 1 for companion computer
    vehicle.parameters['PLND_EST_TYPE'] = 0     # 0 for raw sensor, 1 for kalman filter
    vehicle.parameters['LAND_SPEED'] = 30       # Descend speed of 30cm/s
    return None
# config_PL_params()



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
    # Define the log directory, then start the logging listener thread.
    log_directory = Path(__file__).resolve().parent / "logs"
    logging_listener = start_logging(log_directory)

    args = parse_args(argv=argv)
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
            # print("DroneKit connection timed out!")
            logger.exception("DroneKit connection timed out!")
            sys.exit(1)
        # Other errors
        except Exception as ex:
            # print(f"Error connecting: {ex}")
            logger.exception("Unexpected error while connecting: %s", ex)
            sys.exit(1)
        # This block executes only when init_drone() succeeds.
        else: # attempt to execute the PL mission
            # Set the precision landing parameters.
            config_PL_params(vehicle)
            precision_landing(vehicle=vehicle)
            time.sleep(1)
            return 0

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
        logging_listener.stop()
        logging.shutdown()
# main()



# Name-Main (Main Guard): Main entry point.
if __name__ == "__main__":
    raise SystemExit(main())
    
    
    
    
    























