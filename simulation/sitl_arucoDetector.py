"""
AirByte's deterministic, threaded synthetic ArUco perception source.

Stage 1: this module needs only the Python standard library, not a camera,
OpenCV, DroneKit, ArduPilot, Gazebo, or ROS 2. It publishes immutable,
thread-safe observation snapshots at a configurable frequency.

The supplied SyntheticObservation is a *scenario template*. The worker emits a
new ArucoObservation every cycle, with a new monotonic timestamp, incrementing
sequence number, and detection-statistics snapshot from the same cycle.

This is a latest-value publisher, not a FIFO: a slow consumer may skip
sequences. The sequence field makes such skips observable.
"""




# Python imports
from __future__ import annotations
from ast import Return
from pickle import NONE
from time import monotonic, time
import math
import logging
from threading import Event, Thread, Condition
from enum import Enum
from dataclasses import dataclass
from collections import deque

# NOTE THAT YOU INIT AND STORE A VEHICLE, BUT USE IT NO WHERE, SO OMIT THIS!!
# Autopilot imports
# from dronekit import Vehicle








# -----------------------------------------------------------------------------
# Constants: Logging
# -----------------------------------------------------------------------------
logger = logging.getLogger(name=__name__)
PRINT_WIDTH = 30
LOG_THROTTLE = 30.0



# -----------------------------------------------------------------------------
# Constants: Success rate
# -----------------------------------------------------------------------------
DEFAULT_WINDOW_SIZE = 150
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



@dataclass(frozen=True, slots=True)
class ArucoMarker:
    """One immutable ArUco marker."""
    markerId: int = 0
    sizeCm: float = 0.0
    
    def __post_init__(self) -> None:
        if isinstance(self.markerId, bool) or not isinstance(self.markerId, int) or self.markerId < 0:
            raise ValueError("markerId must be a nonnegative integer")
        if not math.isfinite(self.sizeCm) or self.sizeCm <= 0:
            raise ValueError("sizeCm must be a finite positive value")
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



@dataclass(frozen=True, slots=True)
class ArucoObservation:
    """One published snapshot, including statistics from that same cycle."""
    marker: ArucoMarker
    marker_id: int
    detected: bool
    x_error_cm: float | None
    y_error_cm: float | None
    yaw_error: float | None
    timestamp: float        # to establish age
    sequence: int           # to distinguish observations
    stats: DetectionStats

    @property
    def x_error(self) -> float | None:
        """Compatibility alias requested by the main-thread example (cm)."""
        return self.x_error_cm

    @property
    def y_error(self) -> float | None:
        """Compatibility alias requested by the main-thread example (cm)."""
        return self.y_error_cm

    @property
    def age_s(self) -> float:
        """Returns the current observation's timestamp in seconds."""
        return max(0.0, monotonic() - self.timestamp)
# ArucoObservation



@dataclass(frozen=True, slots=True)
class SyntheticObservation:
    """
    A fixed test scenario; X/Y are centimeters, yaw is degrees.

    `sequence` seeds the first *published* sequence number. `timestamp` is
    a construction timestamp; each published sample gets its own timestamp.
    """
    detected: bool
    marker_id: int
    x_error_cm: float | None
    y_error_cm: float | None
    yaw_error: float | None
    timestamp: float        # to establish age
    sequence: int           # to distinguish observations

    @property
    def x_error(self) -> float | None:
        """Compatibility alias requested by the main-thread example (cm)."""
        return self.x_error_cm

    @property
    def y_error(self) -> float | None:
        """Compatibility alias requested by the main-thread example (cm)."""
        return self.y_error_cm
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



def _validate_scenario(marker: ArucoMarker, inputs: SyntheticObservation) -> None:
    if not isinstance(marker, ArucoMarker) or not isinstance(inputs, SyntheticObservation):
        raise TypeError("current_marker must be ArucoMarker and inputs must be SyntheticObservation")
    if marker.markerId != inputs.marker_id:
        raise ValueError("current_marker.markerId must match inputs.marker_id")
    if not isinstance(inputs.detected, bool):
        raise ValueError("detected must be bool")
    if isinstance(inputs.sequence, bool) or not isinstance(inputs.sequence, int) or inputs.sequence < 0:
        raise ValueError("sequence must be a nonnegative integer")
    if not math.isfinite(inputs.timestamp):
        raise ValueError("timestamp must be finite")
    if inputs.detected:
        for attr in ("x_error_cm", "y_error_cm", "yaw_error"):
            value = getattr(inputs, attr)
            if value is None or isinstance(value, bool) or not isinstance(value, (float, int)) or not math.isfinite(value):
                raise ValueError(f"{attr} must be a finite number when detected=True")
    else:
        # Missed detections are represented by None errors in the publication.
        for attr in ("x_error_cm", "y_error_cm", "yaw_error"):
            value = getattr(inputs, attr)
            if value is not None and (isinstance(value, bool) or not isinstance(value, (float, int)) or not math.isfinite(value)):
                raise ValueError(f"{attr} must be finite or None")
# _validate_scenario()




# -----------------------------------------------------------------------------
# Main Class
# -----------------------------------------------------------------------------
class SITLArucoDetector:
    """
    Background publisher of deterministic ArUco-like observations.

    `read_observation()` waits for the first sample by default, avoiding the
    race where the main thread reads immediately after `start()`. Later calls
    return the latest snapshot unless `after_sequence` is provided.

    ---

    Attributes:
        `vehicle`: 

    ---
    """

    def __init__(
        self,
        # vehicle: Vehicle,
        current_marker: ArucoMarker,
        inputs: SyntheticObservation,
        publish_rate_hz: float,
        window_size: int = DEFAULT_WINDOW_SIZE,
        name: str = "SITLArucoDetector",
    ) -> None:
        """
        Prepare a synthetic detector.
        
        ---

        Returns:
            A synthetic detector object that represents the continually spinning ArUco marker OpenCV detector. 

        ---
        """
        _validate_scenario(current_marker, inputs)
        if not isinstance(publish_rate_hz, (float, int)) or not math.isfinite(publish_rate_hz) or not 0 < publish_rate_hz <= 1000:
            raise ValueError("publish_rate_hz must be finite and in (0, 1000]")
        if isinstance(window_size, bool) or not isinstance(window_size, int) or window_size < 1:
            raise ValueError("window_size must be a positive integer")

        # Logistical members
        # self.vehicle = vehicle
        self.name = name
        self.publish_rate_hz = float(publish_rate_hz)
        self._period_s = 1.0 / self.publish_rate_hz
        self.synthetic_inputs = inputs
        self._next_sequence = inputs.sequence
        self._state: PLState = PLState.INACTIVE

        # Success rate policy members
        self._first_detection = False
        self._found_count = 0
        self._not_found_count = 0
        self._total_runs = 0
        # NOTE: In init, we have maxlen=20 for our detect_window, but we also declare confidence/reliability gate constants within testThreadPL's authorize_position_alignment method, so if you wanna change the window size, you have to update both,
        # Timestamped fixed-size rolling window: (Timestamp, is_detected)
        self._detect_window: deque[tuple[float, bool]] = deque[tuple[float, bool]](maxlen=window_size)

        # Detection component members
        self._marker = current_marker
        self._observation: ArucoObservation | None = None
        self._success_rate: float = 0.0

        # Worker thread members
        self._condition = Condition()   # condition lock guards entire snapshot + statistics
        # self._lock = Lock()             # observation/state lock
        # self._stop_lock = Lock()        # clean-up/close lock
        self._stop_event = Event()
        self._thread: Thread | None = None
        self._started = False
        self._closed = False
        self._worker_error: BaseException | None = None
        self._start_time: float | None = None
        self._first_sample_time: float | None = None
        self._last_sample_time: float | None = None
        return
    # __init__()



    def __str__(self) -> str:
        with self._condition:
            latest = self._observation
        if latest is None:
            return f"{self.name}: no observations yet"
        return (
            f"{self.name}: marker={latest.marker_id}, detected={latest.detected}, "
            f"x={latest.x_error_cm}cm, y={latest.y_error_cm}cm, "
            f"yaw={latest.yaw_error}°, seq={latest.sequence}"
        )
    # __str__()



    def start(self) -> SITLArucoDetector:
        """Start exactly one worker. Start and close are owned by the caller."""
        with self._condition:
            if self._started or self._closed:
                raise RuntimeError("Detector can only be started once")
            self._started = True
            self._start_time = monotonic()
            self._thread = Thread(target=self._marker_detector, name=self.name, daemon=True)
            self._thread.start()
        return self
    # start()
    
    
    
    def set_PLState(self, new_state: PLState) -> None:
        '''Setter for changing states upon transitions.'''
        current_state = self.get_PLState()
        if current_state != new_state:
            # logger.debug(
            #     "State transition: %s → %s",
            #     current_state.name,
            #     new_state.name
            # )
            print(
                f"State transition: {current_state.name} → {new_state.name}"
            )
            with self._condition:
                self._state = new_state
    # set_PLState()



    def get_PLState(self) -> PLState:
        with self._condition:
            return self._state
    # get_PLState()



    def _snapshot_stats_locked(self) -> DetectionStats:
        scored_runs = self._found_count + self._not_found_count
        size = len(self._detect_window)
        found_in_window = sum(found for _, found in self._detect_window)
        return DetectionStats(
            total_runs=self._total_runs,
            scored_runs=scored_runs,
            ignored_runs=self._total_runs - scored_runs,
            found_count=self._found_count,
            not_found_count=self._not_found_count,
            lifetime_success_rate=self._found_count / scored_runs if scored_runs else None,
            window_samples=size,
            window_found=found_in_window,
            rolling_success_rate=found_in_window / size if size else None,
        )
    # _snapshot_stats_locked()


# NOTE THAT THIS METHOD IS THE ORIGINAL THAT DOES NOT ENFORCE THE STATS FREEZE UPON LANDING TOUCHDOWN!
    # def _publish_observation(self) -> None:
    #     """Atomically classify and publish exactly one synthetic sample."""
    #     now = monotonic()
    #     with self._condition:
    #         scenario = self.synthetic_inputs
    #         marker = self._marker
    #         self._total_runs += 1
            
    #         if self._first_sample_time is None:
    #             self._first_sample_time = now
    #         self._last_sample_time = now
            
    #         if not self._first_detection and scenario.detected:
    #             self._first_detection = True
            
    #         if self._first_detection:
    #             if scenario.detected:
    #                 self._found_count += 1
    #             else:
    #                 self._not_found_count += 1
    #             self._detect_window.append((now, scenario.detected))

    #         self._observation = ArucoObservation(
    #             detected=scenario.detected,
    #             marker_id=marker.markerId,
    #             marker=marker,
    #             x_error_cm=scenario.x_error_cm if scenario.detected else None,
    #             y_error_cm=scenario.y_error_cm if scenario.detected else None,
    #             yaw_error=scenario.yaw_error if scenario.detected else None,
    #             sequence=self._next_sequence,
    #             timestamp=now,
    #             stats=self._snapshot_stats_locked(),
    #         )
    #         self._next_sequence += 1
    #         self._condition.notify_all()
    
    
    def _publish_observation(self) -> None:
        """Atomically classify and publish exactly one synthetic sample."""
        now = monotonic()
        with self._condition:
            if self._state == PLState.MISSION_END:
                return  # freeze stats and observations after mission completion
            
            scenario = self.synthetic_inputs
            marker = self._marker
            if self._first_sample_time is None:
                self._first_sample_time = now
            self._last_sample_time = now

            # Keep the original detection-statistics helper as the single writer.
            # Condition() uses an RLock by default, so this nested call is safe.
            self._record_detection(scenario.detected)

            self._observation = ArucoObservation(
                detected=scenario.detected,
                marker_id=marker.markerId,
                marker=marker,
                x_error_cm=scenario.x_error_cm if scenario.detected else None,
                y_error_cm=scenario.y_error_cm if scenario.detected else None,
                yaw_error=scenario.yaw_error if scenario.detected else None,
                sequence=self._next_sequence,
                timestamp=now,
                stats=self._snapshot_stats_locked(),
            )
            self._next_sequence += 1
            self._condition.notify_all()
        return None
    # _publish_observation()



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
        now = monotonic()

        with self._condition:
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


# NOTE THAT THE TWO METHODS BELOW IMPLEMENT THE SAME POLICY AS THE FREEZE STATS POLICY, BUT IN A SLIUGHTLY DIFFERENT MANNER. YOU CHOOSE THE BEST!
    # def _record_detection(self, detected: bool, now: float | None = None) -> None:
    #     """Single detection-counting policy. Safe to call while holding self._condition.

    #     Active mission:
    #     • every processed frame increments _total_runs
    #     • misses before the first acquisition are ignored
    #     • the first detection starts scoring
    #     • later hits and misses update the counts and rolling window
    #     MISSION_END:
    #     • return without changing counters, the window, or the acquisition flag
    #     """
    #     if now is None:
    #         now = monotonic()

    #     with self._condition:
    #         if self._state == PLState.MISSION_END:
    #             return

    #         self._total_runs += 1

    #         if not self._first_detection:
    #             if not detected:
    #                 return
    #             self._first_detection = True

    #         if detected:
    #             self._found_count += 1
    #         else:
    #             self._not_found_count += 1

    #         self._detect_window.append((now, detected))


    # def _publish_observation(self) -> None:
    #     """Publish one snapshot. Counting changes only through _record_detection()."""
    #     now = monotonic()
    #     with self._condition:
    #         scenario = self.synthetic_inputs
    #         marker = self._marker

    #         if self._state != PLState.MISSION_END:
    #             if self._first_sample_time is None:
    #                 self._first_sample_time = now
    #             self._last_sample_time = now
    #             self._record_detection(scenario.detected, now)

    #         self._observation = ArucoObservation(
    #             detected=scenario.detected,
    #             marker_id=marker.markerId,
    #             marker=marker,
    #             x_error_cm=scenario.x_error_cm if scenario.detected else None,
    #             y_error_cm=scenario.y_error_cm if scenario.detected else None,
    #             yaw_error=scenario.yaw_error if scenario.detected else None,
    #             sequence=self._next_sequence,
    #             timestamp=now,
    #             stats=self._snapshot_stats_locked(),
    #         )
    #         self._next_sequence += 1
    #         self._condition.notify_all()


    def _print_stats(self) -> None:
        """Report the synthetic stream's real rate and detection statistics."""
        with self._condition:
            stats = self._snapshot_stats_locked()
            elapsed = monotonic() - self._start_time if self._start_time is not None else 0.0
            sample_span_s = (self._last_sample_time - self._first_sample_time) if (self._last_sample_time is not None and self._first_sample_time is not None) else 0.0

        measured_hz = (stats.total_runs - 1) / sample_span_s if stats.total_runs > 1 and sample_span_s > 0 else 0.0
        print(
            f"Synthetic detector: {stats.total_runs} samples in {elapsed:.2f}s "
            f"(inter-sample ~{measured_hz:.2f} Hz);\nfound={stats.found_count}, "
            f"missed={stats.not_found_count}, ignored={stats.ignored_runs}, "
            f"rolling={stats.rolling_success_rate!r}"
        )
        return None
    # print_stats()



    def _marker_detector(self) -> None:
        """Publish fixed inputs at the requested frequency, no image processing."""
        next_publish = monotonic()
        try:
            while not self._stop_event.is_set():
                self._publish_observation()
                next_publish += self._period_s
                delay = next_publish - monotonic()
                if delay < 0:
                    next_publish = monotonic()  # prevent runaway catch-up after delay
                    delay = self._period_s
                self._stop_event.wait(delay)
        except BaseException as exc:
            logger.exception(msg="Synthetic detector worker failed")
            with self._condition:
                self._worker_error = exc
                self._condition.notify_all()
        return None
    # marker_detector()



    def read_observation(
        self,
        *,
        timeout_s: float = 2.0,
        after_sequence: int | None = None,
    ) -> ArucoObservation:
        """
        Read latest immutable sample; optionally wait for a *newer* sequence.

        Raises TimeoutError if no eligible sample arrives; raises RuntimeError if
        the worker fails or stops before the requested sample is available.
        """
        if not math.isfinite(timeout_s) or timeout_s < 0:
            raise ValueError("timeout_s must be finite and nonnegative")
        deadline = monotonic() + timeout_s
        with self._condition:
            if not self._started:
                raise RuntimeError("Start the detector before reading observations")
            while True:
                # Verify there is no current errors
                if self._worker_error is not None:
                    raise RuntimeError("Detector worker failed") from self._worker_error
                
                # Get the latest observation
                current = self._observation
                if current is not None and (after_sequence is None or current.sequence > after_sequence):
                    return current
                
                # If the latest observation isnt available, then an error occured
                if self._stop_event.is_set() or (self._thread is not None and not self._thread.is_alive()):
                    raise RuntimeError("Detector stopped before a matching observation arrived")
                remaining = deadline - monotonic()
                if remaining <= 0:
                    raise TimeoutError("No matching synthetic observation before timeout")
                self._condition.wait(timeout=remaining)
    # read_observation()



    def subscribe_detection_stats(self) -> DetectionStats:
        """Compatibility method; prefer `read_observation().stats`."""
        with self._condition:
            return self._snapshot_stats_locked()
    # subscribe_detection_stats()



    def _update_inputs(self, *, current_marker: ArucoMarker, inputs: SyntheticObservation) -> None:
        """
        Change scenarios atomically for later missed-target/marker-switch tests.

        A marker switch resets the *rolling* window and acquisition flag, but
        lifetime counters still describe the entire detector session.
        """
        _validate_scenario(current_marker, inputs)
        with self._condition:
            if self._closed:
                raise RuntimeError("Cannot update a closed detector")
            if self._marker.markerId != current_marker.markerId:
                self._detect_window.clear()
                self._first_detection = False
            self._marker = current_marker
            self.synthetic_inputs = inputs
            self._next_sequence = max(self._next_sequence, inputs.sequence)
        return None
    # _update_inputs()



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
        END_TIME = monotonic()
        elapsed_time = int(END_TIME - START_TIME)
        elapsed_min, elapsed_sec = divmod(elapsed_time, 60)

        # Success rate stats
        scored_runs = self._found_count + self._not_found_count
        ignored_runs = self._total_runs - scored_runs
        
        # Avoid divide-by-zero for very short runs
        freq = ((self._total_runs / elapsed_time) * 60) if elapsed_time > 0 else math.inf
        freq = '{:.2f}'.format(freq) if freq != math.inf else 'N/A (∞)'
        print("\n\n********************************************")
        print("*** *** *** TIME STATISTICS *** *** ***")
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
        print("*** *** *** DETECTION STATISTICS *** *** ***")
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
        """Request exit without blocking, and wake any waiting subscribers."""
        self._stop_event.set()
        with self._condition:
            self._condition.notify_all()
    # stop()



    def close(self) -> None:
        """
        Stop, join, and report statistics. Idempotent; no camera to close.
        """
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

        self._closed = True
        if self._started:
            self._print_stats()
    # close()



