# Copyright 2026 DroneSwarming maintainers.
"""Serve geographic mission plans without creating flight command clients."""

import hashlib
import math

import rclpy
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from swarm_geometry.geography import (
    POSITION_COMPARISON_TOLERANCE_M,
    GeographicOrigin,
    geographic_to_enu,
)
from swarm_geometry.site_profile import SoloSite, load_solo_site
from swarm_interfaces.msg import GeographicPosition, GeographicStep, VehicleState
from swarm_interfaces.srv import PlanFlight

from .geojson_plan import (
    Action,
    Mission,
    PlanValidationError,
    Step,
    ValidationCode,
    parse_geojson,
    select_solo_route,
    validate_solo_geometry,
)

ACTION_CODES: dict[Action, int] = {
    Action.TAKEOFF: GeographicStep.TAKEOFF,
    Action.GOTO: GeographicStep.GOTO,
    Action.HOLD: GeographicStep.HOLD,
    Action.LAND: GeographicStep.LAND,
}


def _snapshot_position(state: VehicleState, vehicle_id: str) -> GeographicOrigin:
    """Check the coherence of the executor's freshness-validated start snapshot."""
    if (
        state.vehicle_id != vehicle_id
        or state.header.frame_id != 'local_enu'
        or not state.position_valid
        or not state.velocity_valid
        or not state.global_position_valid
        or not state.global_reference_valid
        or state.source_epoch == 0
        or state.source_sample_time_usec == 0
        or state.local_frame_revision == 0
        or state.armed
        or state.offboard
        or not state.landed
    ):
        raise PlanValidationError(
            ValidationCode.START_UNAVAILABLE,
            'start requires a landed, disarmed, coherent vehicle snapshot',
        )

    try:
        position = GeographicOrigin(
            state.global_position.latitude_deg,
            state.global_position.longitude_deg,
            state.global_position.altitude_amsl_m,
        )
        reference = GeographicOrigin(
            state.reference_latitude_deg,
            state.reference_longitude_deg,
            state.reference_altitude_amsl_m,
        )
        local_position: tuple[float, float, float] = (
            state.position.x,
            state.position.y,
            state.position.z,
        )
        velocity: tuple[float, float, float] = (
            state.velocity.x,
            state.velocity.y,
            state.velocity.z,
        )
        projected: tuple[float, float, float] = geographic_to_enu(position, reference)
        if (
            not all(math.isfinite(value) for value in (*local_position, *velocity))
            or math.dist(projected, local_position) > POSITION_COMPARISON_TOLERANCE_M
        ):
            raise ValueError('local position and geographic reference disagree')
    except ValueError as error:
        raise PlanValidationError(ValidationCode.START_UNAVAILABLE, str(error)) from error
    return position


def _wire_step(step: Step) -> GeographicStep:
    """Serialize a validated geographic step without changing its target."""
    return GeographicStep(
        feature_id=step.feature_id,
        sequence=step.sequence,
        action=ACTION_CODES[step.action],
        target=GeographicPosition(
            latitude_deg=step.target.latitude_deg,
            longitude_deg=step.target.longitude_deg,
            altitude_amsl_m=step.target.altitude_amsl_m,
        ),
        timeout_sec=step.timeout_sec,
        hold_duration_sec=step.hold_duration_sec,
    )


class MissionPlanner(Node):
    """Validate a sole assignment against the installed flight profile."""

    def __init__(self, namespace: str | None = None) -> None:
        """Expose planning for the configured, immutable site."""
        super().__init__('mission_planner', namespace=namespace)
        self.profile: SoloSite = load_solo_site()
        descriptor = ParameterDescriptor(read_only=True)
        configured_profile: str = (
            self.declare_parameter('site_profile', self.profile['site_profile'], descriptor)
            .get_parameter_value()
            .string_value
        )
        if configured_profile != self.profile['site_profile']:
            raise ValueError(f'unsupported geographic site profile {configured_profile!r}')
        self.planning_service = self.create_service(
            PlanFlight, 'mission_planner/plan_flight', self.plan_flight
        )

    def plan_flight(
        self, request: PlanFlight.Request, response: PlanFlight.Response
    ) -> PlanFlight.Response:
        """Return ordered geographic steps after validating the whole route."""
        try:
            mission: Mission = parse_geojson(request.plan_json)
            response.mission_id = mission.mission_id
            response.vehicle_id = request.vehicle_id
            response.site_profile = mission.site_profile
            route: tuple[Step, ...] = select_solo_route(
                mission, request.vehicle_id, request.site_profile, self.profile
            )
            position: GeographicOrigin = _snapshot_position(
                request.starting_state, request.vehicle_id
            )
            validate_solo_geometry(route, position, self.profile)
            response.plan_sha256 = hashlib.sha256(request.plan_json.encode('utf-8')).hexdigest()
            response.mission_timeout_sec = mission.timeout_sec
            response.steps = [_wire_step(step) for step in route]
            response.validation_code = response.OK
            response.success = True
            response.message = 'Validated solo geographic route'
        except PlanValidationError as error:
            response.success = False
            response.validation_code = getattr(PlanFlight.Response, error.code.name)
            response.message = str(error)
        return response


def main() -> None:
    """Run the planning-only service in its ROS namespace."""
    rclpy.init()
    node: MissionPlanner | None = None
    try:
        node = MissionPlanner()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
