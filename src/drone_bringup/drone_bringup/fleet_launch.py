"""Build the peer parameters shared by the fleet launches."""

from __future__ import annotations

import json
from typing import TYPE_CHECKING
from uuid import uuid4

from launch_ros.parameter_descriptions import ParameterValue

if TYPE_CHECKING:
    from drone_bringup.fleet_manifest import AircraftIdentity


def peer_launch_parameters(
    fleet: tuple[AircraftIdentity, ...],
) -> dict[str, dict[str, ParameterValue]]:
    """Generate one boot identity per aircraft and bind its peers to the same identities."""
    boot_ids = {aircraft.vehicle_id: uuid4().hex for aircraft in fleet}
    return {
        aircraft.vehicle_id: {
            'aircraft_id': ParameterValue(aircraft.vehicle_id, value_type=str),
            'boot_id': ParameterValue(boot_ids[aircraft.vehicle_id], value_type=str),
            'peer_bindings': ParameterValue(
                json.dumps(
                    [
                        [peer.namespace, peer.vehicle_id, boot_ids[peer.vehicle_id]]
                        for peer in fleet
                        if peer != aircraft
                    ]
                ),
                value_type=str,
            ),
        }
        for aircraft in fleet
    }
