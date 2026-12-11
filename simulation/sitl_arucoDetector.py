"""
A SITL-Threaded ArUco marker detector for the precision-landing mock perception pipeline.

The goal is for the sitl-detector to mock the real detector by publishing a stream of synthetic observations for the sitl-threaded PL state machine to subscribe to.  

Typical use::

    detector = SITLArucoDetector.start(vehicle)
    x_error, y_error, yaw_error = detector.read()
    detector.stop()

`x_error` and `y_error` are angular offsets from the image center in
radians. 
`yaw_error` is rotation about the Z axis in degrees, matching the
calculation previously used by `testPL.py`. 

`SITLArucoDetector` answers:
What have I observed?

`SITLtestThreadPL` answers:
Is that good enough to move the aircraft into the next state?
"""




# Python imports
import time
import math
import logging
from threading import Event, Lock, Thread
from enum import Enum
from dataclasses import dataclass
from typing_extensions import Self
from collections import deque

# Autopilot imports
from dronekit import Vehicle
from pymavlink import mavutil








# -----------------------------------------------------------------------------
# Constants: Logging
# -----------------------------------------------------------------------------

# I do not call start_logging() in here. 
# The reusable module obtains a named logger, and the main application, e.g., testThreadPL, configures the logging system.
logger = logging.getLogger(__name__)
# ui_logger = logging.getLogger("pl.ui")
# UI_TXT_SEPERATOR_WIDTH = 30
# ui_txt_seperator = '-' * UI_TXT_SEPERATOR_WIDTH
PRINT_WIDTH = 30
LOG_THROTTLE = 30.0



# -----------------------------------------------------------------------------
# Constants: Success rate
# -----------------------------------------------------------------------------

# Enabled upon first successful detection
FIRST_AM_SWITCH = False

# Used to set initial time of function to determine FPS
START_TIME = 0
END_TIME = 0



# -----------------------------------------------------------------------------
# Constants: Computer Vision (camera, opencv, and markers)
# -----------------------------------------------------------------------------

# Container of candidate markers
IDs = ''

# TODO: YOU SHOULD BE ABLE TO COMPRESS THIS MARKER CODE INTO A CLASS!!
# NOTE: AM ≡ ArUco Marker:
# AM1's ID is 21, AM2's ID is 6, and AM3's ID is 27.
AM1_ID = 21 # NOT IN USE
AM2_ID = 6
AM3_ID = 27
ID_TO_FIND = None
IDs_TO_FIND = [
    AM1_ID,  # 0.67" 
    AM2_ID,  # 1.85"
    AM3_ID   # 15.75"
]

# [AM1 = 0.67", AM2 = 1.85", AM3 = 15.75"]
AM1_MARKER_SIZE = 1.7       # 0.67 inch ≈ 1.7 cm
AM2_MARKER_SIZE = 4.67      # 1.85 inch ≈ 4.67 cm
AM3_MARKER_SIZE = 40.0      # 15.75 inch = 40.0 cm
CURRENT_MARKER_SIZE = 0
MARKER_SIZES = [        # ∈ centimeters
    AM1_MARKER_SIZE,    # 1.7 cm
    AM2_MARKER_SIZE,    # 4.67 cm
    AM3_MARKER_SIZE     # 40.0 cm
]

# Detection ranges: Starting at 6m 
# 1.5 < AM3 ≤ 6 (below 1.5m, transfer to the nested marker) 
# 0 < AM2 ≤ 1.5 (below 1.5m, the nested marker finishes the landing)
AM1_DETECTION_HEIGHT = 1.00 # 0
AM2_DETECTION_HEIGHT = 1.25 # 1
AM3_DETECTION_HEIGHT = 1.50 # 2
AM4_DETECTION_HEIGHT = 2.00 # 3
DETECTION_HEIGHTS = [       # ∈ meters
    AM1_DETECTION_HEIGHT,   # 0.5 m
    AM2_DETECTION_HEIGHT,   # 1.0 m
    AM3_DETECTION_HEIGHT,   # 1.5 m
    AM4_DETECTION_HEIGHT    # 2.0 m
]

# NOTE: AM ≡ ArUco Marker: 
# AM1 = 21, AM2 = 6, and AM3 = 27.








# -----------------------------------------------------------------------------
# Structs
# -----------------------------------------------------------------------------
class PLState(Enum):
    INACTIVE = 0
    SEARCHING = 1
    POSITION_ALIGN = 2
    ORIENTATION_ALIGN = 3
    PRECISION_DESCENT = 4
    MISSION_END = 5
    TEST_PL = 6
# PLState



@dataclass(frozen=True)
class ArucoMarker:
    """One immutable ArUco marker."""
    markerId: int = 0
    sizeCm: float = 0.0
# ArucoMarker



@dataclass(frozen=True, slots=True)
class DetectionStats:
    """
    These members are used to calculate the confidence and reliability of our detections. Also to provide a statistical snapshot for callers of the detector. 
    """
    total_runs: int
    scored_runs: int
    ignored_runs: int

    found_count: int
    not_found_count: int

    lifetime_success_rate: float | None

    window_samples: int
    window_found: int

    # The shared vision-health signal and prereq.
    rolling_success_rate: float | None
# DetectionStats



@dataclass(frozen=True)
class ArucoObservation:
    """One immutable result published by :class:`ArucoDetector`."""
    detected: bool
    marker_id: int
    x_error: float | None
    y_error: float | None
    yaw_error: float | None
    timestamp: float        # to establish age
    sequence: int           # to distinguish observations
# ArucoObservation

@dataclass(frozen=True)
class SyntheticObservation:
    """One immutable result published by :class:`ArucoDetector`."""
    detected: bool
    marker_id: int
    # synthetic target position, in cm
    x_error: float | None
    y_error: float | None
    yaw_error: float | None
    timestamp: float        # to establish age
    sequence: int           # to distinguish observations
# SyntheticObservation




# -----------------------------------------------------------------------------
# Custom Type
# -----------------------------------------------------------------------------

# NOTE: TAKE THE 'type' OUT IF RUNNING PYTHON 3.11 OR EARLIER!
# An immutable and reusable type alias for the pose error container 
PoseError = tuple[
    float | None, # x
    float | None, # y
    float | None, # z
    float | None, # yaw
]




# -----------------------------------------------------------------------------
# Main Class
# -----------------------------------------------------------------------------
class SITLArucoDetector:
    """
    ### Continuously detect the active landing marker in a background thread. FIX THE REST!

    ---

    Attributes:
        `vehicle`: 

    ---
    """

    def __init__(
        self,
        vehicle: Vehicle,
        current_marker: ArucoMarker(),
        inputs: SyntheticObservation(),
        publish_rate_hz: float,
        name: str = "SITLArucoDetector",
    ) -> None:
        """
        ### Prepare a synthetic detector.
        
        ---

        Returns:
            A synthetic detector object that represents the continually spinning ArUco marker OpenCV detector. 

        ---
        """

        # Logistical members
        self.vehicle = vehicle
        self.name = name
        self.pub_rate_hz = publish_rate_hz
        self.synthetic_inputs = SyntheticObservation(inputs.x_error, ...)

        # NOTE: ONCE YOU REFACTOR THE PLSTATE ENUM, INIT THIS
        # self._landing_target_enabled: bool
        self._state: PLState = PLState.INACTIVE

        # Success rate policy members
        self._first_detection = False
        self._found_count = 0
        self._not_found_count = 0
        self._total_runs = 0
        # NOTE: In init, we have maxlen=20 for our detect_window, but we also declare confidence/reliability gate constants within testThreadPL's authorize_position_alignment method, so if you wanna change the window size, you have to update both,
        # Timestamped fixed-size rolling window: (Timestamp, is_detected)
        self._detect_window: deque[tuple[float, bool]] = deque[tuple[float, bool]](maxlen=150)

        # Detection component members
        self._current_marker: ArucoMarker = current_marker
        # NOTE: TO GET IMMUTABLE BEHAVIOR BY DEFAULT, USE A TUPLE INSTEAD OF A LIST
        self._pose_error_angles: PoseError = (None, None, None, None)
        self._pose_error_distances: PoseError = (None, None, None, None)
        self._success_rate: float = 0.0

        # Worker thread members
        self._lock = Lock()             # observation/state lock
        self._stop_lock = Lock()        # clean-up/close lock
        self._stop_event = Event()
        self._thread: Thread | None = None
        self._closed: bool = False
        return
    # __init__()


    def __str__(self) -> str:
        x, y, z, yaw = self.subscribe_pose_error_distances()
        return (
            f"{self.__class__.__name__} reports:\n"
            f"Position error: x={x} cm, y={y} cm, z={z} cm\n"
            f"Orientation error: yaw={yaw}°"
        )
    # __str__()



    def start(self) -> Self:
        self._thread = Thread(target=self._marker_detector, name=self.name, daemon=True)
        self._thread.start()
        return self
    # start()



    def set_PLState(self, new_state: PLState) -> None:
        current_state = self.get_PLState()
        if current_state != new_state:
            logger.debug(
                "State transition: %s → %s",
                current_state.name,
                new_state.name
            )
            with self._lock:
                self._state = new_state
    # set_PLState()



    def get_PLState(self) -> PLState:
        with self._lock:
            return self._state
    # get_PLState()



    # TODO: THAT IF YOU DO WANT TO RESET THE WINDOW UPON MARKER TRANSITION, THEN IT WOULD PROB. BE HERE. NOW, YOU JUST NEED TO PASS THE MARKER ID AND IMPLEMENT A GATE.
    def _record_detection(self, detected: bool) -> None:
        """
        Defines precisely what an observation means.

        • every new processed frame increments `_total_runs`
        • misses before acquisition aren't scored
        • first detection begins the scoring period
        • subsequent success/failure is recorded
        • the rolling window receives `(timestamp, detected)`

        It also implements two counting policies: 
            1. `_first_detection`: ignore startup misses until first acquisition.
            2. `MISSION_END`: freeze all statistics after mission completion.
        """
        # Get the timestamp
        now = time.monotonic()

        with self._lock:
            # Freeze every stat AFTER touchdown w/o the state
            # getter bc we have our own lock here.
            if self._state == PLState.MISSION_END:
                return
            
            # One actual detector observation has been completed.
            self._total_runs += 1

            # Ignore startup misses until first acquisition.
            if not self._first_detection:
                if not detected:
                    return

                self._first_detection = True

            # NOTE: SHOULD I BE USING A PLSTATE ENUM FLAG FOR THIS????
            # Everything from first acquisition onward is scored.
            if detected:
                self._found_count += 1
            else:
                self._not_found_count += 1

            # NOTE THAT I THINK IM SUPPOSED TO BE RESETTING THE WINDOW HERE!!!
            # Store the record within our rolling window
            self._detect_window.append((now, detected))
        return None
    # _record_detection()




    def _print_stats(
        self, img: np.ndarray, corners: list, vecs: list, yaw_deg: float
    ) -> None:
        """
        Print the synthetic stats of the mock detected marker.

        Args:
            coords (list): The coordinates of the detected marker.
            img (np.ndarray): The image data.
            corners (list): The corners of the detected marker.
            vecs (list): The rotation and translation vectors.
        """
        
        # Extract the rotation and translation vectors.
        (rvec, tvec) = (vecs[0], vecs[1])

        # NOTE that the difference between the x & y thetas and the x, y, and z components here, is that these are the distances to the center while the thetas are in angle format
        
        # Controller/data values remain numeric.
        x = float(tvec[0])
        y = float(tvec[1])
        z = float(tvec[2])
        yaw_deg = float(yaw_deg)

        # Presentation strings are separate variables.
        marker_position1 = "MARKER POSITION:"
        marker_position2 = f"X = {x:.2f}, Y = {y:.2f}, Z = {z:.2f}"
        marker_orientation1 = "MARKER ORIENTATION:"
        marker_orientation2a = f"YAW = {yaw_deg:.2f}°"
        marker_orientation2b = f"YAW = {yaw_deg:.2f} DEGREES"
        stats_text = (
            f"Found: {self._found_count}, "
            f"Not Found: {self._not_found_count}"
        )
        
        # Print the derived marker coords to the terminal: 
        # part of my baseline print stream
        print(marker_position1)
        print(marker_position2)
        print(marker_orientation1)
        print(marker_orientation2a)
        print(stats_text)

        # NOTE THAT OUR IMMEDIATE GOAL IS TO GET THIS WORKING IN GAZEBO!!
        self._publish_pose_error_distances((x, y, z, yaw_deg))
        return None
    # print_stats()



    def _marker_detector(self) -> None:
        """Publish deterministic synthetic marker observations."""

        publish_rate_hz = 10.0
        period_s = 1.0 / publish_rate_hz
        
        # Stop when the main thread sends the signal
        while not self._stop_event.is_set():
            # Extract the synthetic target position
            x_error = self.synthetic_inputs.x_error
            
            # Synthetic marker-relative yaw, in degrees.
            yaw_error = self.synthetic_inputs.yaw_error
            
            
            self._publish_observation()
            self._record_detection(True) # append to rolling window
            self._stop_event.wait(period_s)

        return None
    # marker_detector()



    def _publish_pose_error_angles(self, error_in_pose: PoseError) -> None:
        with self._lock:
            # Pass-by-value (shallow copy) to simulate a private member.
            self._pose_error_angles = error_in_pose
        return None
    # _publish_pose_error_angles()



    def _publish_pose_error_distances(self, error_in_pose: PoseError) -> None:
        with self._lock:
            # Pass-by-value (shallow copy) to simulate a private member.
            self._pose_error_distances = error_in_pose
        return None
    # _publish_pose_error_distances()



    def subscribe_pose_error_angles(self) -> PoseError:
        """Returns x and y theta angles and the yaw error."""
        with self._lock:
            # Pass-by-value (shallow copy) to simulate a private member.
            return self._pose_error_angles



    def subscribe_pose_error_distances(self) -> PoseError:
        """Returns x, y, z, and the yaw error."""
        with self._lock:
            # Pass-by-value (shallow copy) to simulate a private member.
            return self._pose_error_distances
    # subscribe_pose_error_distances()



    def subscribe_detection_stats(self) -> DetectionStats:
        """
        The method produces two reliablity statistics to authorize physical flight-control operations:

        lifetime_success_rate
                ↓
        diagnostics / experiment results

        rolling_success_rate
                ↓
        flight-state authorization

        To simulate a "pass-by-value" copy, i.e., a snapshot, we create window as a tuple, e.g.:
        
        _live deque_ =
        [(t1, True), (t2, False), (t3, True)]
                            │
                            │ tuple(...)
                            ▼
        _snapshot_ =
        ((t1, True), (t2, False), (t3, True))
        """
        with self._lock:
            total_runs = self._total_runs
            found_count = self._found_count
            not_found_count = self._not_found_count
            # Create a copy of our window 
            window = tuple[tuple[float, bool], ...](self._detect_window)

        scored_runs = found_count + not_found_count
        ignored_runs = total_runs - scored_runs

        lifetime_rate = (
            found_count / scored_runs
            if scored_runs > 0
            else None
        )

        window_samples = len(window) # get the size aka occupancy
        window_found = sum(          # count the successful detections
            # Generator expression uses tuple unpacking
            detected for _, detected in window
        )

        rolling_rate = (
            window_found / window_samples
            if window_samples > 0
            else None
        )

        return DetectionStats(
            total_runs=total_runs,
            scored_runs=scored_runs,
            ignored_runs=ignored_runs,
            found_count=found_count,
            not_found_count=not_found_count,
            lifetime_success_rate=lifetime_rate,
            window_samples=window_samples,
            window_found=window_found,
            rolling_success_rate=rolling_rate,
        )
    # subscribe_detection_stats()



    # TODO: 
    # 1. CENTRALIZE MOST OF THIS!!! 
    # 2. RENAME
    def _print_success_rate(self) -> None:
        """
        Calculates the detection algo's success rate.

        Returns:
            None
        """
        # Time stats
        global END_TIME
        END_TIME = time.monotonic()
        elapsed_time = int(END_TIME - START_TIME)
        elapsed_min, elapsed_sec = divmod(elapsed_time, 60)

        # Success rate stats
        scored_runs = self._found_count + self._not_found_count
        ignored_runs = self._total_runs - scored_runs
        
        # Avoid divide-by-zero for very short runs
        freq = ((self._total_runs / elapsed_time) * 60) if elapsed_time > 0 else math.inf
        freq = '{:.2f}'.format(freq) if freq != math.inf else 'N/A (∞)'
        print("\n\n********************************************")
        print(f"*** *** *** TIME STATISTICS *** *** ***")
        # NOTE: WHAT DOES THIS FREQ. ACTUALLY TELL ME???
        print(f" - Frequency (runs/min): {freq}")
        print(f" - Elapsed Time (min:secs): {elapsed_min:02d}:{elapsed_sec:02d}")
        print(f" - Elapsed Time (raw): {elapsed_time:02d}")
        print(f" - Elapsed Time (raw): {elapsed_time}")
        print(f" - Total Iterations (runs): {self._total_runs}")
        print(f" - Total Minutes: {elapsed_min}")
        print(f" - Total Seconds: {elapsed_sec}")
        print("********************************************\n\n")


        print("\n\n********************************************")
        print(f"*** *** *** DETECTION STATISTICS *** *** ***")
        if ignored_runs < 0:
            print("\nTHERE IS AN ERROR IN THE COUNT!!!")
            print(f"FOUND: {self._found_count}")
            print(f"NOT FOUND: {self._not_found_count}")
            print(f"SCORED: {scored_runs}")
            print(f"IGNORED: {ignored_runs}")
            print(f"TOTAL: {self._total_runs}\n\n")
            return
        if scored_runs > 0:
            success_rate = ((self._found_count / scored_runs) * 100)
        else:
            success_rate = None
        print(f" - Total detector iterations: {self._total_runs}")
        print(f" - Ignored before acquisition: {ignored_runs}")
        print(f" - Scored iterations: {scored_runs}")
        print(f" - Found: {self._found_count}")
        print(f" - Not found: {self._not_found_count}")
        if success_rate is None:
            print(" - Detection success rate: N/A")
        else:
            print("\n\n********************************************")
            print(f"DETECTION SUCCESS RATE (found/total): {success_rate:.2f}%")
            print("********************************************\n\n")
        print("********************************************\n\n")
        return None
    # _print_success_rate()



    def is_running(self) -> bool:
        return (
            self._thread is not None
            and self._thread.is_alive()
        )
    # is_running()



    def stop(self) -> None:
        """Non-blocking request for the detector loop to exit."""
        self._stop_event.set()
    # stop()



    def close(self) -> None:
        """
        Request exit, wait for it, and release resources.
        
        At touchdown:
            detector.set_PLState(PLState.MISSION_END)
            detector.stop()
        """
        with self._stop_lock:
            if self._closed:
                return

            self.stop()

            if self._thread is not None:
                self._thread.join(timeout=2.0)

                # Ensure the detector actually stopped before releasing the camera
                if self._thread.is_alive():
                    raise RuntimeError(
                        "Detector thread did not stop before camera shutdown"
                    )

            self.cam.stop_videoStream()

            if DISPLAY_CAM_FEED:
                cv2.destroyAllWindows()

            self._print_success_rate()
            self._closed = True
    # close()



