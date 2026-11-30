# Copyright 2026 DroneSwarming maintainers.
"""Exercise supported mission operations and start denials in isolated PX4 SITL."""

from __future__ import annotations

import argparse
import json
import math
import os
import signal
import time
from collections import deque
from dataclasses import dataclass, replace
from pathlib import Path

import rclpy
import sitl_mavlink as mavlink
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Point
from pymavlink import mavutil
from rclpy.action import ActionClient
from rclpy.action.client import ClientGoalHandle
from rclpy.node import Node
from sitl_recovery import (
    APPLICATION_COMMAND,
    MODE_TIMEOUT_SEC,
    PX4_COMPONENT_ID,
    PX4_SYSTEM_ID,
    RecoveryRun,
    decode_px4_parameter,
    start,
    stop,
)

from swarm_interfaces.action import ExecuteWaypointMission

GCS_SYSTEM_ID = 255
GCS_COMPONENT_ID = 190
TRANSFER_TIMEOUT_SEC = 5.0
REPLACEMENT_LONGITUDE_E7 = 120
IDLE_OBSERVATION_SEC = 5.0
ALTITUDE_M = 6.0
WAYPOINTS = ((30.0, 0.0), (30.0, 20.0))
MISSION_TYPE = mavlink.MAV_MISSION_TYPE_MISSION
TARGET = (PX4_SYSTEM_ID, PX4_COMPONENT_ID)


@dataclass(frozen=True)
class Item:
    """Capture one normalized, stored mission item independently of selection."""

    index: int
    frame: int
    command: int
    continues: int
    parameters: tuple[float | None, ...]
    latitude_e7: int
    longitude_e7: int
    altitude_amsl_m: float

    @classmethod
    def from_message(cls, message: mavlink.MAVLink_mission_item_int_message) -> Item:
        """Normalize unused NaN parameters for equality and JSON evidence."""
        return cls(
            message.seq,
            message.frame,
            message.command,
            message.autocontinue,
            tuple(
                None if math.isnan(value) else value
                for value in (
                    message.param1,
                    message.param2,
                    message.param3,
                    message.param4,
                )
            ),
            message.x,
            message.y,
            message.z,
        )


def mission_goal(*, lands: bool) -> ExecuteWaypointMission.Goal:
    """Build a short, bounded legacy route for the test world."""
    return ExecuteWaypointMission.Goal(
        frame_id='relative_enu',
        takeoff_altitude_m=ALTITUDE_M,
        waypoint_offsets=[Point(x=east, y=north, z=ALTITUDE_M) for east, north in WAYPOINTS],
        position_tolerance_m=0.75,
        waypoint_timeout_sec=30.0,
        land_after_waypoints=lands,
    )


class MissionStation:
    """Read and upload fixture items through the standard mission service."""

    def __init__(self, link: mavutil.mavfile) -> None:
        """Retain standard mission observations from one pinned SITL vehicle."""
        self.link = link
        self.responses: deque[mavlink.MAVLink_message] = deque()
        self.current: mavlink.MAVLink_mission_current_message | None = None
        self.current_received_sec = 0.0
        self.progress: list[dict[str, float | int]] = []
        self.ever_armed = False
        self.ever_mission = False
        self.effective_parameters: dict[str, int] = {}

    def observe(self, message: mavlink.MAVLink_message) -> None:
        """Keep plan IDs, mission transfer replies, and independent arm observations."""
        if isinstance(message, mavlink.MAVLink_mission_current_message):
            self.current = message
            self.current_received_sec = time.monotonic()
            self.progress.append(
                {
                    'time_sec': self.current_received_sec,
                    'plan_id': message.mission_id,
                    'sequence': message.seq,
                    'total': message.total,
                    'state': message.mission_state,
                }
            )
        elif isinstance(message, mavlink.MAVLink_heartbeat_message):
            armed = bool(message.base_mode & mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
            mode = mavutil.interpret_px4_mode(message.base_mode, message.custom_mode)
            self.ever_armed = self.ever_armed or armed
            self.ever_mission = self.ever_mission or mode == 'MISSION'
        elif isinstance(message, mavlink.MAVLink_param_value_message):
            if message.param_id in ('COM_ARMABLE', 'MIS_TKO_LAND_REQ'):
                self.effective_parameters[message.param_id] = int(
                    decode_px4_parameter(message.param_value, message.param_type)
                )
        elif isinstance(
            message,
            (
                mavlink.MAVLink_mission_count_message,
                mavlink.MAVLink_mission_item_int_message,
                mavlink.MAVLink_mission_request_int_message,
                mavlink.MAVLink_mission_ack_message,
            ),
        ) and (
            message.target_system,
            message.target_component,
            message.mission_type,
        ) == (
            GCS_SYSTEM_ID,
            GCS_COMPONENT_ID,
            MISSION_TYPE,
        ):
            self.responses.append(message)

    def receive(self, run: RecoveryRun, description: str) -> mavlink.MAVLink_message:
        """Wait for exactly one addressed standard transfer response."""
        run.wait(lambda: bool(self.responses), TRANSFER_TIMEOUT_SEC, description)
        return self.responses.popleft()

    def download(self, run: RecoveryRun, expected_items: int) -> tuple[int, tuple[Item, ...]]:
        """Read a bounded route and its stored ID through standard mission download."""
        self.responses.clear()
        self.link.mav.mission_request_list_send(*TARGET, MISSION_TYPE)
        count = self.receive(run, 'stored mission count')
        if not isinstance(count, mavlink.MAVLink_mission_count_message) or (
            count.count != expected_items or count.opaque_id == 0
        ):
            raise RuntimeError('unexpected stored mission count or missing plan ID')
        items: list[Item] = []
        for index in range(count.count):
            self.link.mav.mission_request_int_send(*TARGET, index, MISSION_TYPE)
            reply = self.receive(run, f'stored mission item {index}')
            if (
                not isinstance(reply, mavlink.MAVLink_mission_item_int_message)
                or reply.seq != index
            ):
                raise RuntimeError('unexpected stored mission item sequence')
            items.append(Item.from_message(reply))
        self.link.mav.mission_ack_send(*TARGET, mavlink.MAV_MISSION_ACCEPTED, MISSION_TYPE)
        run.event('stored-route', plan_id=count.opaque_id, item_count=count.count)
        return count.opaque_id, tuple(items)

    def upload(self, run: RecoveryRun, items: tuple[Item, ...]) -> tuple[int, int]:
        """Upload the fixed fixture and return PX4's own transfer result and plan ID."""
        self.responses.clear()
        self.link.mav.mission_count_send(*TARGET, len(items), MISSION_TYPE)
        for item in items:
            reply = self.receive(run, f'upload request for item {item.index}')
            if isinstance(reply, mavlink.MAVLink_mission_ack_message):
                return reply.type, reply.opaque_id
            if (
                not isinstance(reply, mavlink.MAVLink_mission_request_int_message)
                or reply.seq != item.index
            ):
                raise RuntimeError('unexpected upload request sequence')
            parameters = tuple(math.nan if value is None else value for value in item.parameters)
            self.link.mav.mission_item_int_send(
                *TARGET,
                item.index,
                item.frame,
                item.command,
                int(item.index == 0),
                item.continues,
                *parameters,
                item.latitude_e7,
                item.longitude_e7,
                item.altitude_amsl_m,
                MISSION_TYPE,
            )
        reply = self.receive(run, 'upload acknowledgment')
        if not isinstance(reply, mavlink.MAVLink_mission_ack_message):
            raise TypeError('expected terminal upload acknowledgment')
        return reply.type, reply.opaque_id


def submit(run: RecoveryRun, client: ActionClient, *, lands: bool) -> ClientGoalHandle:
    """Submit one public route and require explicit ROS admission."""
    run.wait(client.server_is_ready, 15.0, 'public waypoint action')
    response = client.send_goal_async(mission_goal(lands=lands))
    run.wait(response.done, 10.0, 'public route response')
    goal = response.result()
    if not goal.accepted:
        raise RuntimeError('public route was rejected before vehicle protocol verification')
    return goal


def exercise_replacement(run: RecoveryRun, station: MissionStation, client: ActionClient) -> None:
    """Observe one supported same-count replacement and confirm physical recovery."""
    goal = submit(run, client, lands=True)
    active = goal.get_result_async()
    run.wait(
        lambda: (
            run.mode == 'MISSION'
            and run.armed
            and run.landed_state == mavlink.MAV_LANDED_STATE_IN_AIR
        ),
        MODE_TIMEOUT_SEC,
        'armed airborne Mission mode',
    )
    original_id, original = station.download(run, len(WAYPOINTS) + 2)
    index = next(item.index for item in original if item.command == mavlink.MAV_CMD_NAV_WAYPOINT)
    replacement = tuple(
        replace(item, longitude_e7=item.longitude_e7 + REPLACEMENT_LONGITUDE_E7)
        if item.index == index
        else item
        for item in original
    )
    before_sec = time.monotonic()
    status, plan_id = station.upload(run, replacement)
    run.event(
        'same-count-replacement',
        old_plan_id=original_id,
        new_plan_id=plan_id,
        acknowledgement=status,
    )
    if status == mavlink.MAV_MISSION_ACCEPTED:
        if plan_id in (0, original_id):
            raise RuntimeError('accepted changed mission retained the old identity')
        run.wait(active.done, 10.0, 'old public route aborted after replacement')
        result = active.result()
        if (
            result.status != GoalStatus.STATUS_ABORTED
            or result.result.success
            or 'inconsistent with stored plan' not in result.result.message
        ):
            raise RuntimeError(f'old route accepted the replaced mission: {result.result.message}')
        run.event(
            'old-route-abort',
            verified_waypoints=result.result.completed_waypoints,
            diagnostic=result.result.message,
        )
    else:
        if active.done():
            raise RuntimeError(
                'old mission ended before the operator could verify the replacement denial'
            )
        run.wait(
            lambda: (
                station.current is not None
                and station.current.mission_id == original_id
                and station.current_received_sec > before_sec
            ),
            5.0,
            'original plan continued after replacement denial',
        )
        cancel = goal.cancel_goal_async()
        run.wait(cancel.done, 5.0, 'operator canceled the original route')
        run.wait(active.done, 12.0, 'original route returned a bounded cancellation')
        if active.result().status != GoalStatus.STATUS_CANCELED:
            raise RuntimeError(
                'original route did not confirm cancellation after replacement denial'
            )
    run.verify_hold(before_sec)
    run.verify_landing(run.command_mode('LAND'))
    stored_id, stored = station.download(run, len(original))
    if stored != (replacement if status == mavlink.MAV_MISSION_ACCEPTED else original):
        raise RuntimeError('readback differs from the route accepted by PX4')
    repeated_status, repeated_id = station.upload(run, stored)
    if repeated_status != mavlink.MAV_MISSION_ACCEPTED or repeated_id == 0:
        raise RuntimeError('ground-station re-upload of a stored route did not succeed')
    if station.download(run, len(stored)) != (repeated_id, stored):
        raise RuntimeError('repeating the stored route changed its normalized contents')
    run.event(
        'ground-repeat',
        preceding_id=stored_id,
        repeated_id=repeated_id,
        retained_plan_id=repeated_id == stored_id,
    )


def confirm_idle(run: RecoveryRun, station: MissionStation) -> None:
    """Verify continued independent ground state across multiple fresh heartbeats."""
    started_sec = time.monotonic()
    while time.monotonic() < started_sec + IDLE_OBSERVATION_SEC:
        run.poll()
        if station.ever_armed or station.ever_mission:
            raise RuntimeError('PX4 armed or entered Mission without a permitted route')
    if run.last_mode_sec <= started_sec or run.last_landed_sec <= started_sec:
        raise RuntimeError('idle period lacked independent fresh PX4 state')
    run.event('ground-state-retained', seconds=IDLE_OBSERVATION_SEC)


def verify_busy_upload_denial(
    run: RecoveryRun, station: MissionStation, client: ActionClient
) -> None:
    """Confirm PX4 refuses a second uploader while the ground station owns a transfer."""
    count = len(WAYPOINTS) + 2
    stored = station.download(run, count)
    station.responses.clear()
    station.link.mav.mission_count_send(*TARGET, count, MISSION_TYPE)
    request = station.receive(run, 'ground station owns the pending upload')
    if not isinstance(request, mavlink.MAVLink_mission_request_int_message) or request.seq != 0:
        raise RuntimeError('PX4 did not admit an ordinary operator upload on the ground')
    try:
        goal = submit(run, client, lands=True)
        terminal = goal.get_result_async()
        run.wait(terminal.done, 9.0, 'bounded rejection of the competing mission upload')
        result = terminal.result()
        if (
            result.status != GoalStatus.STATUS_ABORTED
            or result.result.success
            or result.result.completed_waypoints != 0
            or 'Mission upload failed' not in result.result.message
        ):
            raise RuntimeError(f'unexpected competing uploader outcome: {result.result.message}')
        run.event('upload-denied', diagnostic=result.result.message)
    finally:
        station.link.mav.mission_ack_send(
            *TARGET, mavlink.MAV_MISSION_OPERATION_CANCELLED, MISSION_TYPE
        )
    if station.download(run, count) != stored:
        raise RuntimeError('rejected competing upload changed the stored mission')


def exercise_denials(run: RecoveryRun, station: MissionStation, client: ActionClient) -> None:
    """Check PX4 mission feasibility and explicit arming restriction without changing either."""
    for name in ('COM_ARMABLE', 'MIS_TKO_LAND_REQ'):
        run.link.mav.param_request_read_send(*TARGET, name.encode(), -1)
        run.wait(lambda name=name: name in station.effective_parameters, 5.0, f'effective {name}')
    if station.effective_parameters != {'COM_ARMABLE': 0, 'MIS_TKO_LAND_REQ': 3}:
        raise RuntimeError(f'unexpected PX4 denial parameters {station.effective_parameters}')
    for lands, stage in ((False, 'Mission verification'), (True, 'mission arming')):
        goal = submit(run, client, lands=lands)
        terminal = goal.get_result_async()
        run.wait(terminal.done, 20.0, f'bounded failure at {stage}')
        result = terminal.result()
        if (
            result.status != GoalStatus.STATUS_ABORTED
            or result.result.success
            or result.result.completed_waypoints != 0
            or stage not in result.result.message
        ):
            raise RuntimeError(f'unexpected mission denial: {result.result.message}')
        run.event('start-denied', stage=stage, diagnostic=result.result.message)
    verify_busy_upload_denial(run, station, client)
    confirm_idle(run, station)


def main() -> None:
    """Execute the selected case only inside the pinned isolated simulator."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('case', choices=('NATIVE-01', 'NATIVE-02'))
    parser.add_argument('directory', type=Path)
    arguments = parser.parse_args()
    if (
        not Path('/.dockerenv').exists()
        or not Path('/artifacts').is_dir()
        or {interface.name for interface in Path('/sys/class/net').iterdir()} != {'lo'}
        or os.environ.get('ROS_DOMAIN_ID') != '41'
    ):
        parser.error('native mission tests require the isolated headless SITL container')
    mavutil.mavlink = mavlink
    link = mavutil.mavlink_connection(
        'udpin:127.0.0.1:14550',
        source_system=GCS_SYSTEM_ID,
        source_component=GCS_COMPONENT_ID,
    )
    rclpy.init()
    node = Node('sitl_native_mission_observer')
    client = ActionClient(node, ExecuteWaypointMission, '/execute_waypoint_mission')
    command = (
        *APPLICATION_COMMAND,
        'enable_flight_commands:=true',
        'flight_capability_profile:=native',
    )
    application = start(command, arguments.directory / 'application.log')
    station = MissionStation(link)
    with (arguments.directory / 'independent-px4.jsonl').open('w') as events:
        run = RecoveryRun(
            node,
            link,
            events,
            arguments.directory,
            arguments.case,
            observe_message=station.observe,
        )
        try:
            run.wait(run.ready_to_launch, 60.0, 'fresh application and PX4 ground state')
            run.origin = run.position
            if arguments.case == 'NATIVE-01':
                exercise_replacement(run, station, client)
                stored = station.download(run, len(WAYPOINTS) + 2)
                stop(application, signal.SIGINT)
                run.latest_state = None
                station.ever_armed = False
                station.ever_mission = False
                application = start(command, arguments.directory / 'application-restarted.log')
                run.wait(
                    run.ready_to_launch,
                    30.0,
                    'flight-enabled restart observing ground state',
                )
                confirm_idle(run, station)
                if station.download(run, len(WAYPOINTS) + 2) != stored:
                    raise RuntimeError('companion restart modified the stored mission')
            else:
                exercise_denials(run, station, client)
            run.event('verdict', passed=True, maximum_distance_m=run.maximum_distance_m)
        except (RuntimeError, TypeError, ValueError, OSError) as error:
            run.event('verdict', passed=False, reason=str(error))
            raise
        finally:
            (arguments.directory / 'mission-progress.json').write_text(
                json.dumps(
                    {
                        'progress': station.progress,
                        'effective_parameters': station.effective_parameters,
                    },
                    indent=2,
                )
                + '\n',
                encoding='utf-8',
            )
            stop(application, signal.SIGINT)
            client.destroy()
            node.destroy_node()
            rclpy.shutdown()
            link.close()


if __name__ == '__main__':
    main()
