# Copyright 2026 DroneSwarming maintainers.
"""Validate a preloaded set of fixed reservations for synthetic coordination."""

from __future__ import annotations

import hashlib
import json
import math
import re
from dataclasses import dataclass
from itertools import combinations
from typing import TYPE_CHECKING

from swarm_geometry.geography import GeographicOrigin

if TYPE_CHECKING:
    from pathlib import Path

_SCHEMA_VERSION = 1
_MAX_PLAN_BYTES = 65_536
_MAX_ASSIGNMENTS = 64
_ENU_DIMENSIONS = 3
_IDENTIFIER = re.compile(r'[A-Za-z0-9_][A-Za-z0-9_.-]{0,63}')
_PHASES = ('departure', 'survey', 'hold', 'return', 'landing')


class SectorPlanError(ValueError):
    """Report a rejected synthetic plan or assignment."""


@dataclass(frozen=True, slots=True)
class ReservedVolume:
    """Specify closed ENU bounds in meters, including declared margins."""

    phase: str
    minimum_enu_m: tuple[float, float, float]
    maximum_enu_m: tuple[float, float, float]

    def overlaps(self, other: ReservedVolume) -> bool:
        """Treat contact on the boundary as a conflict."""
        return all(
            lower <= other_upper and other_lower <= upper
            for lower, upper, other_lower, other_upper in zip(
                self.minimum_enu_m,
                self.maximum_enu_m,
                other.minimum_enu_m,
                other.maximum_enu_m,
                strict=True,
            )
        )


@dataclass(frozen=True, slots=True)
class SectorAssignment:
    """Reserve all declared phase volumes for one aircraft and one task."""

    aircraft_id: str
    task_id: str
    volumes: tuple[ReservedVolume, ...]


@dataclass(frozen=True, slots=True)
class SectorPlan:
    """Hold the locally approved plan identity and all exclusive reservations."""

    site_id: str
    plan_id: str
    sha256: str
    site_origin: GeographicOrigin
    assignments: tuple[SectorAssignment, ...]


def load_sector_plan(path: Path, *, approved_sha256: str) -> SectorPlan:
    """Check the independently approved digest, full schema, and fleet separation."""
    try:
        with path.open('rb') as plan_file:
            content = plan_file.read(_MAX_PLAN_BYTES + 1)
    except OSError as error:
        message = f'{path}: {error}'
        raise SectorPlanError(message) from error
    if len(content) > _MAX_PLAN_BYTES:
        message = f'sector plan exceeds {_MAX_PLAN_BYTES} bytes'
        raise SectorPlanError(message)
    sha256 = hashlib.sha256(content).hexdigest()
    if sha256 != approved_sha256:
        message = 'sector plan does not match the approved SHA-256 digest'
        raise SectorPlanError(message)
    try:
        document: object = json.loads(content.decode('utf-8'), object_pairs_hook=_unique_object)
    except (ValueError, RecursionError) as error:
        message = f'{path}: {error}'
        raise SectorPlanError(message) from error
    fields = _fields(
        document, {'schema_version', 'site_id', 'plan_id', 'site_origin', 'assignments'}
    )
    if type(fields['schema_version']) is not int or fields['schema_version'] != _SCHEMA_VERSION:
        message = f'sector plan schema_version must be {_SCHEMA_VERSION}'
        raise SectorPlanError(message)

    origin_fields = _fields(
        fields['site_origin'], {'latitude_deg', 'longitude_deg', 'altitude_amsl_m'}
    )
    try:
        site_origin = GeographicOrigin(
            _finite_number(origin_fields['latitude_deg'], 'latitude_deg'),
            _finite_number(origin_fields['longitude_deg'], 'longitude_deg'),
            _finite_number(origin_fields['altitude_amsl_m'], 'altitude_amsl_m'),
        )
    except ValueError as error:
        message = f'site_origin: {error}'
        raise SectorPlanError(message) from error

    entries = fields['assignments']
    if not isinstance(entries, list) or not 1 <= len(entries) <= _MAX_ASSIGNMENTS:
        message = f'assignments must contain between 1 and {_MAX_ASSIGNMENTS} entries'
        raise SectorPlanError(message)
    assignments = tuple(_parse_assignment(entry) for entry in entries)
    _validate_reservations(assignments)
    return SectorPlan(
        _identifier(fields['site_id'], 'site_id'),
        _identifier(fields['plan_id'], 'plan_id'),
        sha256,
        site_origin,
        assignments,
    )


def _unique_object(pairs: list[tuple[str, object]]) -> dict[str, object]:
    """Reject duplicate JSON keys before the parser discards a value."""
    fields: dict[str, object] = {}
    for name, value in pairs:
        if name in fields:
            message = f'duplicate JSON key {name!r}'
            raise SectorPlanError(message)
        fields[name] = value
    return fields


def _fields(value: object, expected: set[str]) -> dict[str, object]:
    """Require all declared fields and reject unexpected fields."""
    if not isinstance(value, dict) or value.keys() != expected:
        message = f'expected exactly these fields: {", ".join(sorted(expected))}'
        raise SectorPlanError(message)
    return value


def _identifier(value: object, field: str) -> str:
    """Read a bounded ASCII identifier."""
    if not isinstance(value, str) or not _IDENTIFIER.fullmatch(value):
        message = f'{field} has an invalid identifier'
        raise SectorPlanError(message)
    return value


def _finite_number(value: object, field: str) -> float:
    """Convert a JSON number into a finite coordinate without coercing booleans."""
    if isinstance(value, (int, float)) and not isinstance(value, bool):
        try:
            number = float(value)
        except OverflowError:
            number = math.inf
        if math.isfinite(number):
            return number
    message = f'{field} must be a finite number'
    raise SectorPlanError(message)


def _enu_corner(value: object, field: str) -> tuple[float, float, float]:
    """Read one corner in east, north, up order."""
    if not isinstance(value, list) or len(value) != _ENU_DIMENSIONS:
        message = f'{field} must contain three ENU coordinates'
        raise SectorPlanError(message)
    east, north, up = value
    return _finite_number(east, field), _finite_number(north, field), _finite_number(up, field)


def _parse_assignment(value: object) -> SectorAssignment:
    """Read one aircraft's task and its five closed reserves."""
    fields = _fields(value, {'aircraft_id', 'task_id', 'volumes'})
    aircraft_id = _identifier(fields['aircraft_id'], 'aircraft_id')
    volumes = _fields(fields['volumes'], set(_PHASES))
    reserved_volumes: list[ReservedVolume] = []
    for phase in _PHASES:
        volume = _fields(volumes[phase], {'minimum_enu_m', 'maximum_enu_m'})
        field_prefix = f'{aircraft_id}/{phase}'
        minimum = _enu_corner(volume['minimum_enu_m'], f'{field_prefix}/minimum_enu_m')
        maximum = _enu_corner(volume['maximum_enu_m'], f'{field_prefix}/maximum_enu_m')
        if any(lower >= upper for lower, upper in zip(minimum, maximum, strict=True)):
            message = f'{field_prefix} must have positive extent along every ENU axis'
            raise SectorPlanError(message)
        reserved_volumes.append(ReservedVolume(phase, minimum, maximum))
    return SectorAssignment(
        aircraft_id, _identifier(fields['task_id'], 'task_id'), tuple(reserved_volumes)
    )


def _validate_reservations(assignments: tuple[SectorAssignment, ...]) -> None:
    """Check unique owners and tasks plus separation between every pair of phase volumes."""
    for left, right in combinations(assignments, 2):
        if left.aircraft_id == right.aircraft_id:
            message = f'duplicate assignment for aircraft {left.aircraft_id}'
            raise SectorPlanError(message)
        if left.task_id == right.task_id:
            message = f'duplicate assignment for task {left.task_id}'
            raise SectorPlanError(message)
        for left_volume in left.volumes:
            for right_volume in right.volumes:
                if left_volume.overlaps(right_volume):
                    message = (
                        f'reservation conflict between {left.aircraft_id}/{left_volume.phase} '
                        f'and {right.aircraft_id}/{right_volume.phase}'
                    )
                    raise SectorPlanError(message)
