# Copyright 2026 DroneSwarming maintainers.
"""Exercise native PX4 recovery through the isolated loopback MAVLink link."""

from __future__ import annotations

import argparse
import json
import math
import os
import signal
import struct
import subprocess
import time
from collections.abc import Callable
from dataclasses import dataclass
from pathlib import Path
from typing import TextIO

import rclpy
from geometry_msgs.msg import Point
from pymavlink import mavutil
from rclpy.action import ActionClient
from rclpy.node import Node

from swarm_interfaces.action import ExecuteWaypointMission, Land
from swarm_interfaces.msg import VehicleState

APPLICATION_COMMAND = ('ros2', 'launch', 'drone_bringup', 'single_vehicle.launch.py')
MODE_TIMEOUT_SEC = 35.0
LAND_TIMEOUT_SEC = 55.0
HOLD_SPEED_MPS = 0.5
HOLD_SETTLE_SEC = 0.5
HOLD_SAMPLE_GAP_SEC = 0.25
HOLD_WINDOW_SEC = 3.0
HOLD_DRIFT_M = 2.0
CONTAINMENT_M = 75.0
ALTITUDE_M = 6.0
PX4_SYSTEM_ID = 1
PX4_COMPONENT_ID = 1
PARAMETERS = (
    'COM_DL_LOSS_T',
    'NAV_DLL_ACT',
    'COM_FAIL_ACT_T',
    'COM_DISARM_LAND',
    'COM_OF_LOSS_T',
    'COM_OBL_RC_ACT',
    'COM_RC_IN_MODE',
    'MAV_SYS_ID',
    'MPC_XY_CRUISE',
    'MPC_LAND_SPEED',
)


FENCE_RADIUS_M = 22.0
MANUAL_CONTROL_PERIOD_SEC = 0.1
MANUAL_CONTROL_NEUTRAL_THROTTLE = 500
SIMULATED_PARAMETERS = {
    'RECOVERY-03': {'COM_DL_LOSS_T': 5, 'NAV_DLL_ACT': 3},
    'RECOVERY-04': {
        'SIM_BAT_DRAIN': 34.0,
        'SIM_BAT_MIN_PCT': 0.0,
        'COM_LOW_BAT_ACT': 2,
    },
    'RECOVERY-05': {'GF_ACTION': 5, 'GF_MAX_HOR_DIST': 0.0},
    'RECOVERY-06': {'COM_RC_IN_MODE': 1, 'COM_RCL_EXCEPT': 0, 'NAV_RCL_ACT': 3},
}


@dataclass(frozen=True)
class Position:
    """PX4 local position and horizontal speed."""

    north_m: float
    east_m: float
    down_m: float
    speed_mps: float


def horizontal_distance(first: Position, second: Position) -> float:
    """Return the distance between two observations in the same local frame."""
    return math.hypot(first.north_m - second.north_m, first.east_m - second.east_m)


def decode_px4_parameter(value: float, parameter_type: int) -> float | int:
    """Decode the PX4 bytewise encoding for the selected parameter types."""
    if parameter_type == mavutil.mavlink.MAV_PARAM_TYPE_INT32:
        return int.from_bytes(struct.pack('<f', value), byteorder='little', signed=True)
    if parameter_type == mavutil.mavlink.MAV_PARAM_TYPE_REAL32:
        return value
    raise ValueError(f'unsupported PX4 parameter type {parameter_type}')


def start(command: tuple[str, ...], log: Path) -> subprocess.Popen[bytes]:
    """Start one owned process group and save its output and invocation."""
    log.with_suffix('.command.json').write_text(json.dumps(command) + '\n')
    with log.open('wb') as output:
        return subprocess.Popen(
            command, start_new_session=True, stdout=output, stderr=subprocess.STDOUT
        )


def stop(process: subprocess.Popen[bytes], shutdown_signal: signal.Signals) -> int:
    """Signal the owned process group and reap its leader within a fixed deadline."""
    try:
        os.killpg(process.pid, shutdown_signal)
    except ProcessLookupError:
        pass
    try:
        return process.wait(timeout=10.0)
    except subprocess.TimeoutExpired:
        os.killpg(process.pid, signal.SIGKILL)
        process.wait(timeout=5.0)
        raise RuntimeError(
            f'process group {process.pid} required forced cleanup'
        ) from None


class RecoveryRun:
    """Own scenario stimuli and capture the independent PX4 observations."""

    def __init__(
        self,
        node: Node,
        link: mavutil.mavfile,
        events: TextIO,
        directory: Path,
        case_id: str,
        *,
        observe_message: Callable[[mavutil.mavlink.MAVLink_message], None] | None = None,
    ) -> None:
        self.node = node
        self.link = link
        self.events = events
        self.directory = directory
        self.observe_message = observe_message
        self.simulated_parameters = SIMULATED_PARAMETERS.get(case_id, {})
        self.parameter_names = (*PARAMETERS, *self.simulated_parameters)
        self.latest_state: VehicleState | None = None
        self.node.create_subscription(
            VehicleState, '/vehicle_state', self.receive_state, 10
        )
        self.parameters: dict[str, float | int] = {}
        self.mode = ''
        self.armed = False
        self.system_status = mavutil.mavlink.MAV_STATE_UNINIT
        self.last_mode_sec = 0.0
        self.landed_state = mavutil.mavlink.MAV_LANDED_STATE_UNDEFINED
        self.last_landed_sec = 0.0
        self.position: Position | None = None
        self.origin: Position | None = None
        self.last_position_sec = 0.0
        self.maximum_distance_m = 0.0
        self.send_ground_heartbeat = True
        self.next_heartbeat_sec = 0.0
        self.send_manual_control = case_id == 'RECOVERY-06'
        self.next_manual_control_sec = 0.0

    def receive_state(self, message: VehicleState) -> None:
        """Retain the latest application state for readiness and link invalidation."""
        self.latest_state = message

    def event(self, name: str, **fields: str | float | bool | None) -> None:
        """Write one timestamped observation or stimulus to the evidence stream."""
        self.events.write(
            json.dumps({'time_sec': time.monotonic(), 'event': name, **fields}) + '\n'
        )
        self.events.flush()

    def poll(self) -> None:
        """Advance ROS and drain the independent MAVLink observations."""
        now_sec = time.monotonic()
        if self.send_ground_heartbeat and now_sec >= self.next_heartbeat_sec:
            self.link.mav.heartbeat_send(
                mavutil.mavlink.MAV_TYPE_GCS,
                mavutil.mavlink.MAV_AUTOPILOT_INVALID,
                0,
                0,
                mavutil.mavlink.MAV_STATE_ACTIVE,
            )
            self.next_heartbeat_sec = now_sec + 0.25
        if self.send_manual_control and now_sec >= self.next_manual_control_sec:
            self.link.mav.manual_control_send(
                PX4_SYSTEM_ID, 0, 0, MANUAL_CONTROL_NEUTRAL_THROTTLE, 0, 0
            )
            self.next_manual_control_sec = now_sec + MANUAL_CONTROL_PERIOD_SEC
        while (message := self.link.recv_match(blocking=False)) is not None:
            if (message.get_srcSystem(), message.get_srcComponent()) != (
                PX4_SYSTEM_ID,
                PX4_COMPONENT_ID,
            ):
                continue
            received_sec = time.monotonic()
            if self.observe_message is not None:
                self.observe_message(message)
            match message.get_type():
                case 'HEARTBEAT':
                    self.last_mode_sec = received_sec
                    self.mode = mavutil.interpret_px4_mode(
                        message.base_mode, message.custom_mode
                    )
                    self.armed = bool(
                        message.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED
                    )
                    self.system_status = message.system_status
                    self.event(
                        'heartbeat',
                        mode=self.mode,
                        armed=self.armed,
                        state=self.system_status,
                    )
                case 'EXTENDED_SYS_STATE':
                    self.last_landed_sec = received_sec
                    self.landed_state = message.landed_state
                    self.event('land-detection', state=self.landed_state)
                case 'LOCAL_POSITION_NED':
                    self.last_position_sec = received_sec
                    self.position = Position(
                        message.x,
                        message.y,
                        message.z,
                        math.hypot(message.vx, message.vy),
                    )
                    if self.origin is not None:
                        distance_m = horizontal_distance(self.origin, self.position)
                        self.maximum_distance_m = max(
                            distance_m, self.maximum_distance_m
                        )
                        if not math.isfinite(distance_m) or distance_m > CONTAINMENT_M:
                            raise RuntimeError(
                                f'recovery containment exceeded at {distance_m:.2f} m'
                            )
                    self.event(
                        'position',
                        north_m=message.x,
                        east_m=message.y,
                        down_m=message.z,
                        horizontal_speed_mps=self.position.speed_mps,
                    )
                case 'PARAM_VALUE':
                    if message.param_id in self.parameter_names:
                        self.parameters[message.param_id] = decode_px4_parameter(
                            message.param_value, message.param_type
                        )
                case 'STATUSTEXT':
                    self.event('px4-status-text', message=message.text)
        rclpy.spin_once(self.node, timeout_sec=0.03)

    def wait(
        self, condition: Callable[[], bool], timeout_sec: float, description: str
    ) -> None:
        """Bound every observed transition while continuing to process telemetry."""
        deadline_sec = time.monotonic() + timeout_sec
        while time.monotonic() < deadline_sec:
            self.poll()
            if condition():
                self.event('verified', assertion=description)
                return
        raise RuntimeError(f'timed out waiting for {description}; PX4 mode {self.mode}')

    def ready_to_launch(self) -> bool:
        """Require fresh application telemetry and independent ground detection."""
        state = self.latest_state
        return (
            state is not None
            and state.status_valid
            and state.position_valid
            and state.global_position_valid
            and state.global_reference_valid
            and state.land_state_valid
            and state.landed
            and not state.armed
            and not state.failsafe
            and self.position is not None
            and self.landed_state == mavutil.mavlink.MAV_LANDED_STATE_ON_GROUND
            and not self.armed
        )

    def capture_parameters(self) -> None:
        """Read the effective value of each relevant firmware parameter."""
        for name in self.parameter_names:
            deadline_sec = time.monotonic() + 5.0
            while name not in self.parameters and time.monotonic() < deadline_sec:
                self.link.mav.param_request_read_send(
                    PX4_SYSTEM_ID, PX4_COMPONENT_ID, name.encode(), -1
                )
                retry_sec = time.monotonic() + 0.5
                while name not in self.parameters and time.monotonic() < retry_sec:
                    self.poll()
            if name not in self.parameters:
                raise RuntimeError(f'PX4 did not return parameter {name}')
        (self.directory / 'px4-parameters.json').write_text(
            json.dumps(
                {name: self.parameters[name] for name in self.parameter_names}, indent=2
            )
            + '\n'
        )

    def set_fence(self) -> None:
        """Introduce the simulated horizontal fence after PX4 accepts the original route."""
        self.parameters.pop('GF_MAX_HOR_DIST')
        self.link.mav.param_set_send(
            PX4_SYSTEM_ID,
            PX4_COMPONENT_ID,
            b'GF_MAX_HOR_DIST',
            FENCE_RADIUS_M,
            mavutil.mavlink.MAV_PARAM_TYPE_REAL32,
        )
        self.wait(
            lambda: self.parameters.get('GF_MAX_HOR_DIST') == FENCE_RADIUS_M,
            5.0,
            'PX4 readback of the simulated horizontal fence',
        )
        self.event('fence-configured', radius_m=FENCE_RADIUS_M)

    def activate_mission(self) -> None:
        """Admit a stored route and confirm the actual aircraft is armed and airborne."""
        mission = ActionClient(
            self.node, ExecuteWaypointMission, '/execute_waypoint_mission'
        )
        self.wait(mission.server_is_ready, 30.0, 'public mission server')
        goal = ExecuteWaypointMission.Goal(
            frame_id='relative_enu',
            takeoff_altitude_m=ALTITUDE_M,
            waypoint_offsets=[
                Point(x=east_m, y=north_m, z=ALTITUDE_M)
                for east_m, north_m in (
                    (40.0, 0.0),
                    (40.0, 30.0),
                    (0.0, 30.0),
                    (0.0, 0.0),
                )
            ],
            position_tolerance_m=0.75,
            waypoint_timeout_sec=30.0,
            land_after_waypoints=True,
        )
        response = mission.send_goal_async(goal)
        self.wait(response.done, 10.0, 'mission goal response')
        if not response.result().accepted:
            raise RuntimeError('native mission request was rejected')
        self.wait(
            lambda: (
                self.mode == 'MISSION'
                and self.armed
                and self.landed_state == mavutil.mavlink.MAV_LANDED_STATE_IN_AIR
            ),
            MODE_TIMEOUT_SEC,
            'armed airborne PX4 Mission mode',
        )

    def command_mode(self, mode: str) -> float:
        """Send an independent simulated ground-station mode request."""
        request_sec = time.monotonic()
        self.event('independent-mode-request', requested_mode=mode)
        base_mode, main_mode, sub_mode = mavutil.px4_map[mode]
        self.link.mav.command_long_send(
            PX4_SYSTEM_ID,
            PX4_COMPONENT_ID,
            mavutil.mavlink.MAV_CMD_DO_SET_MODE,
            0,
            base_mode,
            main_mode,
            sub_mode,
            0,
            0,
            0,
            0,
        )
        return request_sec

    def verify_hold(self, after_sec: float) -> None:
        """Verify firmware Hold and a settled local position across fresh observations."""

        def hold_mode() -> bool:
            """Require a fresh armed Hold observation."""
            return (
                self.last_mode_sec > after_sec and self.mode == 'LOITER' and self.armed
            )

        self.wait(hold_mode, MODE_TIMEOUT_SEC, 'independent armed PX4 Hold mode')
        stable_since: float | None = None
        previous_sample_sec = after_sec

        def settled_speed() -> bool:
            """Require advancing low-speed positions for a continuous settle interval."""
            nonlocal stable_since, previous_sample_sec
            if self.position is None or self.last_position_sec <= previous_sample_sec:
                return False
            sample_gap_sec = self.last_position_sec - previous_sample_sec
            previous_sample_sec = self.last_position_sec
            if not hold_mode() or self.position.speed_mps > HOLD_SPEED_MPS:
                stable_since = None
                return False
            if stable_since is None or sample_gap_sec > HOLD_SAMPLE_GAP_SEC:
                stable_since = self.last_position_sec
            return self.last_position_sec - stable_since >= HOLD_SETTLE_SEC

        self.wait(settled_speed, 10.0, 'continuous settled speed in Hold')
        anchor = self.position
        assert anchor is not None
        start_sec = time.monotonic()
        maximum_drift_m = 0.0
        while time.monotonic() < start_sec + HOLD_WINDOW_SEC:
            self.poll()
            assert self.position is not None
            maximum_drift_m = max(
                maximum_drift_m, horizontal_distance(anchor, self.position)
            )
            if not hold_mode():
                raise RuntimeError('PX4 left independent Hold during the drift window')
            if maximum_drift_m > HOLD_DRIFT_M:
                message = f'Independent Hold drift {maximum_drift_m:.3f} m exceeds {HOLD_DRIFT_M} m'
                raise RuntimeError(message)
        if self.last_mode_sec <= start_sec or self.last_position_sec <= start_sec:
            raise RuntimeError('Hold window lacked fresh PX4 observations')
        self.event('hold-drift', maximum_drift_m=maximum_drift_m, limit_m=HOLD_DRIFT_M)

    def verify_disabled_restart(self) -> None:
        """Verify the restarted application observes Hold and rejects new flight authority."""
        self.latest_state = None
        land = ActionClient(self.node, Land, '/mission_execution/land')
        self.wait(
            lambda: (
                land.server_is_ready()
                and self.latest_state is not None
                and self.latest_state.status_valid
                and self.latest_state.armed
                and self.latest_state.holding
                and self.latest_state.setpoint_publication_count == 0
            ),
            25.0,
            'restarted application observing armed Hold without setpoint output',
        )
        response = land.send_goal_async(Land.Goal(timeout_sec=20.0))
        self.wait(response.done, 5.0, 'flight-disabled restart goal response')
        if response.result().accepted or self.mode != 'LOITER' or not self.armed:
            raise RuntimeError('restart accepted ROS landing or left PX4 Hold')
        self.event(
            'verified', assertion='disabled restart rejected a public flight goal'
        )

    def verify_landing(self, after_sec: float, require_failsafe: bool = False) -> None:
        """Verify a fresh firmware Land transition followed by ground detection and disarm."""
        self.wait(
            lambda: (
                self.last_mode_sec > after_sec
                and self.mode == 'LAND'
                and self.armed
                and (
                    not require_failsafe
                    or self.system_status == mavutil.mavlink.MAV_STATE_CRITICAL
                )
            ),
            MODE_TIMEOUT_SEC,
            'armed PX4 Land mode',
        )
        self.wait(
            lambda: (
                self.last_mode_sec > after_sec
                and self.last_landed_sec > after_sec
                and self.landed_state == mavutil.mavlink.MAV_LANDED_STATE_ON_GROUND
                and not self.armed
            ),
            LAND_TIMEOUT_SEC,
            'independent landed and disarmed confirmation',
        )

    def exercise(self, case_id: str, agent_command: tuple[str, ...]) -> None:
        """Inject the selected fault and exercise recovery on the same PX4 instance."""
        agent = start(agent_command, self.directory / 'agent.log')
        application: subprocess.Popen[bytes] | None = None
        restarted: subprocess.Popen[bytes] | None = None
        application_stopped = False
        try:
            application = start(
                (*APPLICATION_COMMAND, 'enable_flight_commands:=true'),
                self.directory / 'application.log',
            )
            self.wait(
                self.ready_to_launch, 60.0, 'fresh application and PX4 ground state'
            )
            self.origin = self.position
            self.capture_parameters()
            if self.parameters['MAV_SYS_ID'] != PX4_SYSTEM_ID:
                raise RuntimeError(
                    'effective MAVLink system ID disagrees with the simulated aircraft'
                )
            for name, expected in self.simulated_parameters.items():
                if self.parameters[name] != expected:
                    raise RuntimeError(
                        f'effective {name} is {self.parameters[name]}, expected {expected}'
                    )
            self.activate_mission()
            fault_time_sec = time.monotonic()
            self.event('injected-fault', case=case_id)
            if case_id == 'RECOVERY-01':
                os.killpg(application.pid, signal.SIGSTOP)
                application_stopped = True
            elif case_id == 'RECOVERY-02':
                if stop(agent, signal.SIGKILL) != -signal.SIGKILL:
                    raise RuntimeError('XRCE agent exited before the fault')
                self.wait(
                    lambda: (
                        self.latest_state is not None
                        and not self.latest_state.status_valid
                    ),
                    10.0,
                    'application invalidates PX4 status after ROS transport loss',
                )
            elif case_id == 'RECOVERY-03':
                if stop(application, signal.SIGKILL) != -signal.SIGKILL:
                    raise RuntimeError('application exited before the fault')
                self.send_ground_heartbeat = False
                self.event('ground-station-heartbeat-disabled')
                self.verify_landing(fault_time_sec, require_failsafe=True)
                return
            elif case_id == 'RECOVERY-04':
                self.verify_landing(fault_time_sec, require_failsafe=True)
                return
            elif case_id == 'RECOVERY-05':
                self.set_fence()
                self.verify_landing(fault_time_sec, require_failsafe=True)
                return
            elif case_id == 'RECOVERY-06':
                self.send_manual_control = False
                self.event('manual-control-disabled')
                self.verify_landing(fault_time_sec, require_failsafe=True)
                return

            self.wait(
                lambda: (
                    self.last_mode_sec >= fault_time_sec + 2.0
                    and self.mode == 'MISSION'
                    and self.armed
                ),
                8.0,
                'stored mission still active after the injected loss',
            )
            self.verify_hold(self.command_mode('LOITER'))
            if case_id == 'RECOVERY-01':
                if stop(application, signal.SIGKILL) != -signal.SIGKILL:
                    raise RuntimeError(
                        'paused application exited before the restart fault'
                    )
                self.wait(
                    lambda: self.node.count_publishers('/vehicle_state') == 0,
                    35.0,
                    'exited application removed from DDS discovery',
                )
                restarted = start(
                    APPLICATION_COMMAND, self.directory / 'application-restarted.log'
                )
                self.verify_disabled_restart()
            self.verify_landing(self.command_mode('LAND'))
        finally:
            for name, process in (
                ('restarted', restarted),
                ('application', application),
                ('agent', agent),
            ):
                if process is not None and process.poll() is None:
                    shutdown_signal = (
                        signal.SIGKILL
                        if name == 'application' and application_stopped
                        else signal.SIGINT
                    )
                    self.event(
                        'process-exit',
                        process_name=name,
                        status=stop(process, shutdown_signal),
                    )


def main() -> None:
    """Run a case only inside the isolated headless PX4 harness."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        'case_id', choices=('RECOVERY-01', 'RECOVERY-02', *SIMULATED_PARAMETERS)
    )
    parser.add_argument('directory', type=Path)
    arguments = parser.parse_args()
    if (
        not Path('/.dockerenv').exists()
        or not Path('/artifacts').is_dir()
        or {interface.name for interface in Path('/sys/class/net').iterdir()} != {'lo'}
        or os.environ.get('ROS_DOMAIN_ID') != '41'
    ):
        parser.error(
            'recovery scenarios require the networkless headless SITL container'
        )
    link = mavutil.mavlink_connection(
        'udpin:127.0.0.1:14550', source_system=255, source_component=190
    )
    rclpy.init()
    node = Node('sitl_recovery_observer')
    try:
        with (arguments.directory / 'independent-px4.jsonl').open('w') as events:
            run = RecoveryRun(
                node, link, events, arguments.directory, arguments.case_id
            )
            try:
                run.exercise(
                    arguments.case_id, (str(Path.cwd() / 'scripts/xrce-agent'),)
                )
            except (RuntimeError, ValueError, OSError) as error:
                run.event('verdict', passed=False, reason=str(error))
                raise
            run.event('verdict', passed=True, maximum_distance_m=run.maximum_distance_m)
    finally:
        node.destroy_node()
        rclpy.shutdown()
        link.close()


if __name__ == '__main__':
    main()
