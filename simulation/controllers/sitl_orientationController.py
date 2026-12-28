"""
AirByte orientation controller (v0.3, SITL-first).

Adapted from the user's mode_3 implementation.  The public align_orientation()
returns True ONLY when an airborne vehicle in GUIDED reaches and sustains the
commanded vehicle heading.  This is not yet marker-relative yaw verification.

No flight connection, arming, or takeoff occurs in this module. The caller owns
vehicle lifecycle and safety/failsafe policies.
"""
from __future__ import annotations

import logging
import math
import time
from dataclasses import dataclass
from enum import Enum, auto

from dronekit import Vehicle, VehicleMode
from pymavlink import mavutil

LOGGER = logging.getLogger(__name__)
GUIDED_FM = "GUIDED"
DEFAULT_YAW_SPEED = 20.0
CW = 1
CCW = -1
RELATIVE_YAW = 1


def wrap360_deg(degrees: float) -> float:
    return degrees % 360.0


def wrap180_deg(degrees: float) -> float:
    return (degrees + 180.0) % 360.0 - 180.0


def yaw_error_deg(target: float, current: float) -> float:
    return abs(wrap180_deg(target - current))


def _finite_number(value: object) -> bool:
    return isinstance(value, (float, int)) and not isinstance(value, bool) and math.isfinite(value)


def get_current_heading_deg(vehicle: Vehicle) -> float | None:
    """Get heading [0,360), preferring ATTITUDE.yaw, then heading, then AHRS2.

    AHRS2 is a custom attribute on AirByte's editable DroneKit branch.
    """
    attitude = getattr(vehicle, "attitude", None)
    yaw = getattr(attitude, "yaw", None)
    if _finite_number(yaw):
        return wrap360_deg(math.degrees(yaw))
    heading = getattr(vehicle, "heading", None)
    if _finite_number(heading):
        return wrap360_deg(float(heading))
    ahrs2_yaw = getattr(vehicle, "ahrs2_yaw", None)
    if _finite_number(ahrs2_yaw):
        return wrap360_deg(math.degrees(ahrs2_yaw))
    return None


@dataclass(frozen=True, slots=True)
class AlignmentPlan:
    """
    The plan to execute.
    """
    initial_heading_deg: float
    measured_yaw_deg: float
    speed_deg_s: float
    target_heading_deg: float
    magnitude_deg: float
    direction: int

    @classmethod
    def from_measurement(
        cls, initial_heading_deg: float,
        measured_yaw_deg: float, speed_deg_s: float
    ) -> "AlignmentPlan":
        """
        Get some initial values.
        """
        # NOTE THAT THIS MIGHT BE THE SECOND "VALIDATION" YOUVE PERFORMED, W/ THE 1ST BEING IN THE 'DETAILED' METHOD!!!
        # Value validation
        if not all(
            _finite_number(value=x) for x in
            (initial_heading_deg, measured_yaw_deg, speed_deg_s)
        ):
            raise ValueError("All alignment inputs must be finite numbers")

        # The marker's coord sys. spans this range exclusively.
        if not -180.0 <= measured_yaw_deg < 180.0:
            raise ValueError("Marker-relative yaw must be in [-180,180) degrees")

        # Max speed
        if not 0 < speed_deg_s <= 90.0:
            raise ValueError("Yaw speed must be in (0,90] deg/s")

        # Return a complete plan object
        return cls(
            initial_heading_deg=wrap360_deg(degrees=initial_heading_deg),
            measured_yaw_deg=measured_yaw_deg,
            speed_deg_s=speed_deg_s,
            target_heading_deg=wrap360_deg(degrees=initial_heading_deg + measured_yaw_deg),
            magnitude_deg=abs(measured_yaw_deg),
            direction=CCW if measured_yaw_deg < 0 else CW,
        )
    # from_measurement()
# AlignmentPlan


class OrientationStatus(Enum):
    """
    Denotess the current command's status.
    """
    INVALID_INPUT = auto()
    NOT_AIRBORNE = auto()
    MODE_TIMEOUT = auto()
    HEADING_UNAVAILABLE = auto()
    SEND_FAILED = auto()
    HEADING_TIMEOUT = auto()
    HEADING_VERIFIED = auto()
# OrientationStatus


@dataclass(frozen=True, slots=True)
class OrientationResult:
    """
    To report the command's outcome in detail.
    """
    status: OrientationStatus
    reason: str
    mode_confirmed: bool = False # confirm the appropriate fm
    command_sent: bool = False
    heading_verified: bool = False
    initial_heading_deg: float | None = None
    target_heading_deg: float | None = None
    last_heading_deg: float | None = None
    # None = COMMAND_ACK not monitored, NOT a negative acknowledgement.
    command_ack_accepted: bool | None = None

    @property
    def success(self) -> bool:
        """Executes if all variables are satisfied"""
        return self.status is OrientationStatus.HEADING_VERIFIED
    # success()
# OrientationResult



def _airborne(vehicle: Vehicle, min_altitude_m: float) -> bool:
    if getattr(vehicle, "armed", False) is not True:
        return False
    loc = getattr(vehicle, "location", None)
    rel = getattr(loc, "global_relative_frame", None)
    alt = getattr(rel, "alt", None)
    return _finite_number(value=alt) and alt >= min_altitude_m
# _airborne()



def verify_guided_fm(
    vehicle: Vehicle, timeout_s: float = 10.0,
    poll_s: float = 0.2
) -> bool:
    """Inspect flightmode. Request GUIDED if needed."""
    print(f"\nDisabling {vehicle.mode.name}, and enabling {GUIDED_FM} now...\n")
    if getattr(getattr(vehicle, "mode", None), "name", None) == GUIDED_FM:
        return True
    # Enable the GUIDED flightmode, and establish a timeout
    vehicle.mode = VehicleMode(GUIDED_FM)
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        if getattr(getattr(vehicle, "mode", None), "name", None) == GUIDED_FM:
            return True
        time.sleep(poll_s)
    # Verify the flightmode
    return getattr(getattr(vehicle, "mode", None), "name", None) == GUIDED_FM
# verify_guided_fm()



def set_local_ned_yaw(vehicle: Vehicle, plan: AlignmentPlan) -> None:
    """
    Send MAV_CMD_CONDITION_YAW with a RELATIVE magnitude and signed direction.

    param1 = absolute rotation magnitude, param3 = requested rotation direction,
    param4 = 1 for relative yaw.  A successful send is not an ACK.
    """
    msg = vehicle.message_factory.command_long_encode(
        0, 0, mavutil.mavlink.MAV_CMD_CONDITION_YAW, 0,
        plan.magnitude_deg, plan.speed_deg_s, plan.direction,
        RELATIVE_YAW, 0, 0, 0,
    )
    vehicle.send_mavlink(msg)
    vehicle.flush()
    return None
# set_local_ned_yaw()



def _wait_for_heading(
    vehicle: Vehicle, target_deg: float, *,
    tolerance_deg: float, timeout_s: float,
    stable_for_s: float, min_samples: int,
    poll_s: float
) -> tuple[bool, float | None]:
    """
    Verify repeated heading reads; future work: timestamp each MAVLink sample.

    Repeated readings from the DroneKit cache are NOT proof of fresh ATTITUDE
    messages. This is adequate for naive SITL heading-response smoke tests,
    not for final marker-relative transition authorization.
    
    NOTE that since attitude is exposed by DK, then its possible to setup an observer and listener callback to report whenever a message arrives or the value has changed. Since attitude represent state, then it reports when the value has changed. 
    """
    deadline = time.monotonic() + timeout_s
    stable_since: float | None = None
    stable_count = 0
    last: float | None = None
    while time.monotonic() < deadline:
        if getattr(getattr(vehicle, "mode", None), "name", None) != GUIDED_FM:
            return False, last
        heading = get_current_heading_deg(vehicle)
        now = time.monotonic()
        if heading is not None:
            last = heading
            if yaw_error_deg(target=target_deg, current=heading) <= tolerance_deg:
                if stable_since is None:
                    stable_since = now
                    stable_count = 0
                stable_count += 1
                # How many times has the craft been within the threshold
                if stable_count >= min_samples and now - stable_since >= stable_for_s:
                    return True, last
            else:
                stable_since = None
                stable_count = 0
        else:
            stable_since = None
            stable_count = 0
        time.sleep(poll_s)
    return False, last
# _wait_for_heading()



def _align_orientation_detailed(
    vehicle: Vehicle,
    yaw_deg: float,
    speed: float = DEFAULT_YAW_SPEED,
    *,
    tolerance_deg: float = 5.0,
    timeout_s: float = 20.0,
    mode_timeout_s: float = 10.0,
    stable_for_s: float = 0.6,
    min_samples: int = 3,
    poll_s: float = 0.2,
    min_altitude_m: float = 0.5,
) -> OrientationResult:
    """
    Command relative yaw; report verified vehicle-heading response.

    Caller must supply yaw_deg using the vetted marker/sign convention.
    No camera-based verification occurs here.
    """
    # Argument validation start
    if not (_finite_number(value=yaw_deg) and _finite_number(value=speed)):
        return OrientationResult(
            status=OrientationStatus.INVALID_INPUT,
            reason="Nonfinite yaw or speed"
        )
    if not all(
        _finite_number(value=x) and x > 0 for x in
        (tolerance_deg, timeout_s, mode_timeout_s, poll_s, min_altitude_m)
    ):
        return OrientationResult(
            status=OrientationStatus.INVALID_INPUT,
            reason="Invalid positive parameter"
        )
    if not (_finite_number(value=stable_for_s) and stable_for_s >= 0 and
            isinstance(min_samples, int) and min_samples >= 1):
        return OrientationResult(
            status=OrientationStatus.INVALID_INPUT,
            reason="Invalid stability parameters"
        )
    if not _airborne(vehicle, min_altitude_m):
        return OrientationResult(
            status=OrientationStatus.NOT_AIRBORNE,
            reason="Vehicle must be armed and above minimum relative altitude"
        )
    # Argument validation end


    # Confirm heading is populated, then get it
    initial = get_current_heading_deg(vehicle)
    if initial is None:
        return OrientationResult(
            status=OrientationStatus.HEADING_UNAVAILABLE,
            reason="Initial heading unavailable"
        )

    try: # constructing an alignment plan
        plan = AlignmentPlan.from_measurement(
            initial_heading_deg=initial,
            measured_yaw_deg=yaw_deg,
            speed_deg_s=speed
        )
    except ValueError as exc:
        return OrientationResult(
            status=OrientationStatus.INVALID_INPUT, reason=str(exc)
        )

    try: # enabling GUIDED flightmode
        guided = verify_guided_fm(vehicle, timeout_s=mode_timeout_s, poll_s=poll_s)
    except Exception as exc:
        return OrientationResult(
            status=OrientationStatus.MODE_TIMEOUT,
            reason=f"Mode request failed: {exc}",
            initial_heading_deg=initial,
            target_heading_deg=plan.target_heading_deg
        )

    if not guided: # then abort
        return OrientationResult(
            status=OrientationStatus.MODE_TIMEOUT,
            reason="GUIDED not confirmed",
            initial_heading_deg=initial,
            target_heading_deg=plan.target_heading_deg
        )

    # Mode switching may take time ∴ rebase the yaw target on the latest heading.
    current = get_current_heading_deg(vehicle)
    if current is None:
        return OrientationResult(
            status=OrientationStatus.HEADING_UNAVAILABLE,
            reason="Heading unavailable after GUIDED confirmation",
            mode_confirmed=True, initial_heading_deg=initial
        )

    # Construct the new plan with the rebased yaw target
    plan = AlignmentPlan.from_measurement(
        initial_heading_deg=current,
        measured_yaw_deg=yaw_deg,
        speed_deg_s=speed
    )
    LOGGER.info(
        "Yaw plan: initial=%.2f target=%.2f delta=%.2f speed=%.2f",
        current, plan.target_heading_deg, yaw_deg, speed
    )

    try: # executing the alignment
        set_local_ned_yaw(vehicle, plan)
    except Exception as exc:
        return OrientationResult(
            status=OrientationStatus.SEND_FAILED,
            reason=str(exc),
            mode_confirmed=True,
            initial_heading_deg=current,
            target_heading_deg=plan.target_heading_deg
        )

    # Wait for the confirmation, and get the latest heading value
    verified, last = _wait_for_heading(
        vehicle, target_deg=plan.target_heading_deg,
        tolerance_deg=tolerance_deg, timeout_s=timeout_s,
        stable_for_s=stable_for_s, min_samples=min_samples, poll_s=poll_s,
    )

    # Success: return the detailed align-plan result
    if verified:
        LOGGER.info(
            "Yaw heading verified: target=%.2f actual=%.2f",
            plan.target_heading_deg, last
        )
        return OrientationResult(
            status=OrientationStatus.HEADING_VERIFIED,
            reason="Vehicle heading stable within tolerance",
            mode_confirmed=True, command_sent=True,
            heading_verified=True,
            initial_heading_deg=current,
            target_heading_deg=plan.target_heading_deg,
            last_heading_deg=last
        )

    # The align-plan failed somehwere
    return OrientationResult(
        status=OrientationStatus.HEADING_TIMEOUT,
        reason="Heading did not stabilize before timeout (or GUIDED was lost)",
        mode_confirmed=True, command_sent=True,
        initial_heading_deg=current,
        target_heading_deg=plan.target_heading_deg,
        last_heading_deg=last
    )
# _align_orientation_detailed()



def _align_orientation(
    vehicle: Vehicle,
    yaw_deg: float,
    speed: float = DEFAULT_YAW_SPEED,
    **kwargs,
) -> bool:
    """Backwards-compatible SM API: True only if vehicle heading was verified."""
    result = _align_orientation_detailed(vehicle, yaw_deg, speed, **kwargs)
    LOGGER.info(msg=f"align_orientation status={result.status.name} reason={result.reason}")
    return result.success
# align_orientation()




