"""
AirByte SITL position-controller counterpart: command-path test, not XY control.

Preserves the four original controller functions.  The main state machine owns
parameter configuration and transitions.  No camera, LANDING_TARGET, takeoff,
landing, or connection lifecycle is implemented here.

Verified against the API shape of 5anperez/dronekit-python modernizeMaster.
"""
from __future__ import annotations

from dataclasses import dataclass
from enum import Enum, auto
from threading import Event, Lock
from time import monotonic

from dronekit import Vehicle

LOITER_FM = "LOITER"
GUIDED_FM = "GUIDED"
RC3_HOVER_PWM = 1500
RC7_PRECLOITER_PWM = 2000
RC7_PRECLOITER_OPTION = 39


class PositionStatus(Enum):
    CONFIG_NOT_VERIFIED = auto()
    ACTIVATION_FAILED = auto()
    DWELL_FAILED = auto()
    HANDOFF_OR_RELEASE_FAILED = auto()
    INPUT_VERIFIED = auto()
# PositionStatus


@dataclass(frozen=True, slots=True)
class RCSample:
    elapsed_s: float
    rc3_pwm: int
    rc7_pwm: int
# RCSample


@dataclass(frozen=True, slots=True)
class PositionResult:
    """Command/input evidence only; not evidence of lateral convergence."""
    status: PositionStatus
    reason: str
    initial_rc3_pwm: int | None
    initial_rc7_pwm: int | None
    dwell_samples: tuple[RCSample, ...] = ()
    guided_handoff_confirmed: bool = False # confirm the appropriate fm
    overrides_released: bool = False
    # None: ArduPilot RCI2.OMask has not been checked in the DataFlash log.
    override_mask_verified: bool | None = None

    @property
    def success(self) -> bool:
        return self.status is PositionStatus.INPUT_VERIFIED
    # success()
# PositionResult


def _verify_configuration(vehicle: Vehicle) -> bool:
    """Stage 1 guard for the SM. Reads parameters; never changes them."""
    return vehicle.parameters.get(name="RC7_OPTION") == RC7_PRECLOITER_OPTION
# verify_configuration()


def _verify_rc_input(
    vehicle: Vehicle,
    *,
    channel: int,
    expected_pwm: int,
    timeout_s: float = 3.0,
) -> bool:
    """Stage 2: subscribe FIRST, issue override, wait for fresh RC_CHANNELS."""
    matched = Event()
    field = f"chan{channel}_raw"

    def listener(_vehicle, _name, message) -> None:
        if getattr(message, field, None) == expected_pwm:
            matched.set()

    vehicle.add_message_listener(name="RC_CHANNELS", fn=listener)
    try:
        vehicle.channels.overrides[str(channel)] = expected_pwm
        return matched.wait(timeout=timeout_s)
    finally:
        vehicle.remove_message_listener(name="RC_CHANNELS", fn=listener)
# _verify_rc_input()


def verify_rc3_input(vehicle: Vehicle, timeout_s: float = 3.0) -> bool:
    return _verify_rc_input(
        vehicle, channel=3, expected_pwm=RC3_HOVER_PWM, timeout_s=timeout_s
    )
# verify_rc3_input()


def verify_rc7_input(vehicle: Vehicle, timeout_s: float = 3.0) -> bool:
    return _verify_rc_input(
        vehicle, channel=7, expected_pwm=RC7_PRECLOITER_PWM, timeout_s=timeout_s
    )
# verify_rc7_input()


def set_flightmode(vehicle: Vehicle, flightMode: str, timeout_s: float = 10.0) -> None:
    """ModernizeMaster's wait_for_mode() BOTH sets the mode and waits for it."""
    print(f"\nDisabling {vehicle.mode.name}, and enabling {flightMode} now...\n")
    vehicle.wait_for_mode(mode=flightMode, timeout=timeout_s)
    return None
# set_flightmode()


def enable_precision_loiter(
    vehicle: Vehicle,
    *,
    rc_timeout_s: float = 3.0,
    mode_timeout_s: float = 10.0,
) -> None:
    """Keep the physical controller's RC3 -> LOITER -> RC7 sequence."""
    # RC3 ≡ throttle and hover_throttle ≡ 1500pwm, ∴ set RC3 = 1500 to hover whilst ∈ loiter fm
    if not verify_rc3_input(vehicle, timeout_s=rc_timeout_s):
        raise TimeoutError("RC3=1500 not confirmed by RC_CHANNELS")

    # Set loiter fm, which is the precision loiter precursor
    if vehicle.mode.name != LOITER_FM:
        set_flightmode(vehicle, flightMode=LOITER_FM, timeout_s=mode_timeout_s)

    # RC7 ≡ precision loiter fm, ∴ enable for position alignment
    if not verify_rc7_input(vehicle, timeout_s=rc_timeout_s):
        raise TimeoutError("RC7=2000 not confirmed by RC_CHANNELS")
    return None
# enable_precision_loiter()



def _record_dwell(vehicle: Vehicle, dwell_s: float) -> tuple[RCSample, ...]:
    """
    Passively record RC3 and RC7 during the original five-second dwell.

    No overrides are retransmitted here. This deliberately exposes timeout
    behavior. A separate live test should establish timeout policy first.
    """
    samples: list[RCSample] = []
    lock = Lock()
    started = monotonic()

    def listener(_vehicle, _name, message) -> None:
        sample = RCSample(
            elapsed_s=monotonic() - started,
            rc3_pwm=int(message.chan3_raw),
            rc7_pwm=int(message.chan7_raw),
        )
        with lock:
            samples.append(sample)
        return None
    # listener()

    vehicle.add_message_listener(name="RC_CHANNELS", fn=listener)
    try:
        Event().wait(timeout=dwell_s)
    finally:
        vehicle.remove_message_listener(name="RC_CHANNELS", fn=listener)
    with lock:
        return tuple[RCSample, ...](samples)
# _record_dwell()



def disable_precision_loiter(vehicle: Vehicle, mode_timeout_s: float = 10.0) -> None:
    """
    Hand control back to GUIDED BEFORE releasing the RC3 safeguard.

    If mode handoff fails, leave RC overrides untouched and let the owning
    SITL mission apply its explicit flight-recovery policy (normally LAND).
    """
    # NOTE that we implicitly disable the precision loiter fm by enabling guided fm such that the 
    # channel override release is safely ignored, and the craft thereby continues to hover
    if vehicle.mode.name != GUIDED_FM:
        set_flightmode(vehicle, flightMode=GUIDED_FM, timeout_s=mode_timeout_s)

    # Release the channel overrides
    vehicle.channels.overrides["7"] = None
    vehicle.channels.overrides["3"] = None
    return None
# disable_precision_loiter()



def _align_position_detailed(
    vehicle: Vehicle,
    x: float,
    y: float,
    *,
    configuration_verified: bool = False,
    dwell_s: float = 5.0,
) -> PositionResult:
    """
    Verify the RC command path from POSITION_ALIGN. Never assess X/Y here.

    The SM should call verify_configuration() before this method. Stage 3
    (RCI2.OMask) remains an offline DataFlash-log check and is NOT asserted.
    The caller owns TAKEOFF, LAND, timeout policy, and state transitions.
    """
    # Get the copter's initial RC values for throttle and channel 7
    initial3 = vehicle.channels["3"]
    initial7 = vehicle.channels["7"]

    if not configuration_verified:
        return PositionResult(
            status=PositionStatus.CONFIG_NOT_VERIFIED,
            reason="SM has not confirmed RC7_OPTION=39",
            initial_rc3_pwm=initial3,
            initial_rc7_pwm=initial7,
        )

    status = PositionStatus.INPUT_VERIFIED
    reason = "RC3 and RC7 observed at requested PWM during the dwell"
    samples: tuple[RCSample, ...] = ()
    handoff = False
    released = False

    try:
        print(f"\nAligning position: x={x} cm, y={y} cm (command-level SITL test)")
        enable_precision_loiter(vehicle)
        samples = _record_dwell(vehicle, dwell_s=dwell_s)
        if not samples or not all(
            s.rc3_pwm == RC3_HOVER_PWM and s.rc7_pwm == RC7_PRECLOITER_PWM
            for s in samples
        ):
            status = PositionStatus.DWELL_FAILED
            reason = "RC3/RC7 did not remain at the requested PWM in observed dwell samples"
        elif samples[-1].elapsed_s < max(0.0, dwell_s - 1.0):
            status = PositionStatus.DWELL_FAILED
            reason = "No RC_CHANNELS sample near the end of the dwell"

    except Exception as exc:
        status = PositionStatus.ACTIVATION_FAILED
        reason = f"Position-controller activation failed: {exc}"

    finally:
        try:
            disable_precision_loiter(vehicle)

            # Confirm the required guided flightmode
            handoff = vehicle.mode.name == GUIDED_FM
            released = (
                "3" not in vehicle.channels.overrides and
                "7" not in vehicle.channels.overrides
            )
        except Exception as exc:
            status = PositionStatus.HANDOFF_OR_RELEASE_FAILED
            reason = f"Safe GUIDED handoff or override release failed: {exc}"

    # Verify all operations succeeded
    if status is PositionStatus.INPUT_VERIFIED and not (handoff and released):
        status = PositionStatus.HANDOFF_OR_RELEASE_FAILED
        reason = "GUIDED handoff or local override removal was not confirmed"

    return PositionResult(
        status=status,
        reason=reason,
        initial_rc3_pwm=initial3,
        initial_rc7_pwm=initial7,
        dwell_samples=samples,
        guided_handoff_confirmed=handoff,
        overrides_released=released,
    )
# _align_position_detailed()


def _align_position(vehicle: Vehicle, x: float, y: float, **kwargs) -> bool:
    """SM-compatible Boolean facade; detailed evidence remains available."""
    configured = _verify_configuration(vehicle) 
    result = _align_position_detailed(
        vehicle=vehicle, x=x, y=y,
        configuration_verified=configured,
        **kwargs,
    )
    print(f"Altitude after position alignment: {vehicle.location.global_relative_frame.alt}")
    print(f"Position test result: {result.status.name}: {result.reason}")
    print(f"RC3/RC7 baseline: {result.initial_rc3_pwm}/{result.initial_rc7_pwm}")
    print(f"RC_CHANNELS samples during dwell: {len(result.dwell_samples)}")
    for sample in result.dwell_samples:
        print(f"  t={sample.elapsed_s:.2f}s RC3={sample.rc3_pwm} RC7={sample.rc7_pwm}")
    print("Stage 3 RCI2.OMask: UNVERIFIED (inspect BIN log after test)")
    
    if result.success:
        print("Precision Loiter activation input verified!")
    return result.success 
# align_position()
