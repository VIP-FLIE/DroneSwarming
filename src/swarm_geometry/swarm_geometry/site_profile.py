"""Load the installed single-vehicle SITL profile."""

import json
from pathlib import Path
from typing import TypedDict


class SoloSite(TypedDict):
    """Provide the commissioned profile and bounds for solo execution."""

    site_profile: str
    altitude_datum: str
    pad_latitude_deg: float
    pad_longitude_deg: float
    pad_altitude_amsl_m: float
    minimum_east_m: float
    maximum_east_m: float
    minimum_north_m: float
    maximum_north_m: float
    minimum_cruise_altitude_amsl_m: float
    maximum_cruise_altitude_amsl_m: float
    touchdown_radius_m: float
    maximum_start_horizontal_error_m: float
    maximum_ground_altitude_error_m: float
    horizontal_arrival_tolerance_m: float
    vertical_arrival_tolerance_m: float
    horizontal_settling_speed_mps: float
    vertical_settling_speed_mps: float
    settling_duration_sec: float
    maximum_position_sample_gap_sec: float
    maximum_horizontal_speed_mps: float
    maximum_vertical_speed_mps: float
    maximum_horizontal_acceleration_mps2: float
    maximum_vertical_acceleration_mps2: float
    containment_margin_m: float
    command_margin_sec: float
    maximum_mission_timeout_sec: float
    maximum_takeoff_timeout_sec: float
    maximum_goto_timeout_sec: float
    maximum_hold_timeout_sec: float
    maximum_land_timeout_sec: float
    recovery_timeout_sec: float


def load_solo_site() -> SoloSite:
    """Read the profile shipped with this geometry package."""
    with Path(__file__).with_name('vip_windy_solo_v1.json').open(encoding='utf-8') as profile_file:
        profile: SoloSite = json.load(profile_file)
    return profile
