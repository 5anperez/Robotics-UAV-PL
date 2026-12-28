"""Minimal ArduPilot SITL landing helpers for AirByte's state-machine owner.

Target API: 5anperez/dronekit-python, branch modernizeMaster.
No forced midair disarm; mode request and flight-state observation are distinct.
"""
from __future__ import annotations

from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from dronekit import Vehicle

LAND_FM = "LAND"


def request_land(vehicle: Vehicle, *, mode_timeout_s: float = 10.0) -> None:
    """Request LAND once and wait for mode confirmation, not touchdown."""
    if not vehicle.armed:
        return
    if vehicle.mode.name != LAND_FM:
        vehicle.wait_for_mode(mode=LAND_FM, timeout=mode_timeout_s)


def await_disarm(vehicle: Vehicle, *, timeout_s: float = 90.0) -> None:
    """Wait for observed disarming, typically by ArduPilot after landing."""
    if not vehicle.armed:
        return
    vehicle.wait_for(
        condition=lambda: not vehicle.armed,
        timeout=timeout_s,
        errmsg="LAND did not complete with observed disarm",
    )


def land_and_wait(
    vehicle: Vehicle,
    *,
    mode_timeout_s: float = 10.0,
    disarm_timeout_s: float = 90.0,
) -> None:
    """Blocking landing operation for both normal and abort flight paths.

    Do not claim success on mode-change alone. Raise TimeoutError on failure.
    The state machine decides whether and when to call this helper.
    """
    request_land(vehicle, mode_timeout_s=mode_timeout_s)
    await_disarm(vehicle, timeout_s=disarm_timeout_s)
