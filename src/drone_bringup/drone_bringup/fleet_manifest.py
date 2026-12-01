"""Parse versioned fleet identities for localhost, flight-disabled bringup."""

from __future__ import annotations

import json
import re
from dataclasses import dataclass
from ipaddress import AddressValueError, IPv4Address
from typing import TYPE_CHECKING, Literal

if TYPE_CHECKING:
    from pathlib import Path

_SCHEMA_VERSION = 1
_MAX_PX4_SYSTEM_ID = 255
_MAX_XRCE_CLIENT_KEY = (1 << 31) - 1
_MAX_UDP_PORT = 65_535
_AIRFRAME_ID = re.compile(r'[A-Za-z0-9][A-Za-z0-9_.-]*')
_ROS_IDENTIFIER = re.compile(r'[A-Za-z_][A-Za-z0-9_]{0,63}')
_ROS_PATH = re.compile(r'(/[A-Za-z_][A-Za-z0-9_]*)+')
_MAVLINK_LISTENER = re.compile(r'udpin://([0-9.]{7,15}):([1-9][0-9]{0,4})')
_AIRCRAFT_FIELDS = {
    'airframe_id',
    'vehicle_id',
    'namespace',
    'px4_topic_prefix',
    'xrce_client_key',
    'px4_system_id',
    'mission_connection_url',
    'flight_capability_profile',
}


class FleetManifestError(ValueError):
    """Report a fleet configuration unsafe or invalid for this launch."""


@dataclass(frozen=True, slots=True)
class MavlinkListener:
    """Identify a UDP input port and its local IPv4 interface binding."""

    address: IPv4Address
    port: int

    @property
    def url(self) -> str:
        """Express the local binding in the MAVSDK connection URL format."""
        return f'udpin://{self.address}:{self.port}'


@dataclass(frozen=True, slots=True)
class AircraftIdentity:
    """Keep commissioning identity and application and PX4 bindings together."""

    airframe_id: str
    vehicle_id: str
    namespace: str
    px4_topic_prefix: str
    xrce_client_key: int
    px4_system_id: int
    mission_listener: MavlinkListener
    flight_capability_profile: Literal['native']

    def launch_arguments(self, *, enable_flight_commands: bool = False) -> dict[str, str]:
        """Configure the namespaced native stack to verify both commissioned controller links."""
        return {
            'namespace': self.namespace,
            'vehicle_id': self.vehicle_id,
            'px4_topic_prefix': self.px4_topic_prefix,
            'px4_system_id': str(self.px4_system_id),
            'mission_connection_url': self.mission_listener.url,
            'flight_capability_profile': self.flight_capability_profile,
            'require_explicit_landing': 'true',
            'require_verified_px4_identity': 'true',
            'enable_flight_commands': 'true' if enable_flight_commands else 'false',
        }


def load_fleet_manifest(path: Path) -> tuple[AircraftIdentity, ...]:
    """Read a complete version 1 manifest and reject conflicting aircraft bindings."""
    try:
        with path.open(encoding='utf-8') as manifest_file:
            document: object = json.load(manifest_file, object_pairs_hook=_unique_json_object)
    except (OSError, ValueError) as error:
        message = f'{path}: {error}'
        raise FleetManifestError(message) from error

    if not isinstance(document, dict) or document.keys() != {'schema_version', 'aircraft'}:
        message = 'manifest requires exactly schema_version and aircraft'
        raise FleetManifestError(message)
    _bounded_integer(document['schema_version'], 'schema_version', _SCHEMA_VERSION)
    aircraft = document['aircraft']
    if not isinstance(aircraft, list) or not aircraft:
        message = 'aircraft must be a non-empty array'
        raise FleetManifestError(message)

    identities = tuple(_parse_identity(entry, index) for index, entry in enumerate(aircraft))
    _check_unique_bindings(identities)
    return identities


def _unique_json_object(pairs: list[tuple[str, object]]) -> dict[str, object]:
    """Reject repeated object keys before the decoder can discard a value."""
    values: dict[str, object] = {}
    for name, value in pairs:
        if name in values:
            message = f'duplicate JSON key {name!r}'
            raise FleetManifestError(message)
        values[name] = value
    return values


def _parse_identity(entry: object, index: int) -> AircraftIdentity:
    """Validate one manifest row and attach its index to validation errors."""
    if not isinstance(entry, dict) or entry.keys() != _AIRCRAFT_FIELDS:
        message = f'aircraft[{index}] requires exactly {", ".join(sorted(_AIRCRAFT_FIELDS))}'
        raise FleetManifestError(message)
    if entry['flight_capability_profile'] != 'native':
        message = f'aircraft[{index}].flight_capability_profile must be native'
        raise FleetManifestError(message)
    try:
        return AircraftIdentity(
            airframe_id=_matching_string(entry['airframe_id'], _AIRFRAME_ID, 'airframe_id'),
            vehicle_id=_matching_string(entry['vehicle_id'], _ROS_IDENTIFIER, 'vehicle_id'),
            namespace=_matching_string(entry['namespace'], _ROS_PATH, 'namespace'),
            px4_topic_prefix=_matching_string(
                entry['px4_topic_prefix'], _ROS_PATH, 'px4_topic_prefix'
            ),
            xrce_client_key=_bounded_integer(
                entry['xrce_client_key'], 'xrce_client_key', _MAX_XRCE_CLIENT_KEY
            ),
            px4_system_id=_bounded_integer(
                entry['px4_system_id'], 'px4_system_id', _MAX_PX4_SYSTEM_ID
            ),
            mission_listener=_parse_listener(entry['mission_connection_url']),
            flight_capability_profile='native',
        )
    except FleetManifestError as error:
        message = f'aircraft[{index}].{error}'
        raise FleetManifestError(message) from error


def _matching_string(value: object, pattern: re.Pattern[str], field_name: str) -> str:
    """Require a string in the canonical form of the named identity field."""
    if not isinstance(value, str) or not pattern.fullmatch(value):
        message = f'{field_name} has an invalid format'
        raise FleetManifestError(message)
    return value


def _bounded_integer(value: object, field_name: str, maximum: int) -> int:
    """Read a positive integer within its configured bound without coercion."""
    if isinstance(value, bool) or not isinstance(value, int) or not 1 <= value <= maximum:
        message = f'{field_name} must be an integer in [1, {maximum}]'
        raise FleetManifestError(message)
    return value


def _parse_listener(value: object) -> MavlinkListener:
    """Require a canonical MAVSDK UDP input URL with an explicit loopback binding."""
    match = _MAVLINK_LISTENER.fullmatch(value) if isinstance(value, str) else None
    if match is None:
        message = 'mission_connection_url must use udpin://IPv4:port'
        raise FleetManifestError(message)
    try:
        address = IPv4Address(match[1])
    except AddressValueError as error:
        message = 'mission_connection_url must have a valid IPv4 address'
        raise FleetManifestError(message) from error
    if not address.is_loopback:
        message = 'mission_connection_url must bind an IPv4 loopback address'
        raise FleetManifestError(message)
    port = _bounded_integer(int(match[2]), 'mission_connection_url port', _MAX_UDP_PORT)
    return MavlinkListener(address, port)


def _check_unique_bindings(identities: tuple[AircraftIdentity, ...]) -> None:
    """Reject two aircraft claiming the same physical or logical binding."""
    seen: dict[tuple[str, str | int | MavlinkListener], int] = {}
    for index, identity in enumerate(identities):
        bindings = (
            ('airframe_id', identity.airframe_id),
            ('vehicle_id', identity.vehicle_id),
            ('namespace', identity.namespace),
            ('px4_topic_prefix', identity.px4_topic_prefix),
            ('xrce_client_key', identity.xrce_client_key),
            ('px4_system_id', identity.px4_system_id),
            ('mission_connection_url', identity.mission_listener),
        )
        for field_name, value in bindings:
            key = (field_name, value)
            if key in seen:
                message = f'duplicate {field_name} in aircraft[{seen[key]}] and aircraft[{index}]'
                raise FleetManifestError(message)
            seen[key] = index
