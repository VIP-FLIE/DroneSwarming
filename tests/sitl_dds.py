"""Observe one PX4 SITL instance through DDS and submit the normal mission file."""

from __future__ import annotations

import argparse
import json
import math
import os
import re
import signal
import subprocess
import time
from collections import Counter
from collections.abc import Callable
from contextlib import ExitStack
from pathlib import Path
from typing import TextIO

import rclpy
from ament_index_python.packages import get_package_prefix
from flight_test.runner import ros_value_to_json
from px4_msgs.msg import OffboardControlMode, TrajectorySetpoint, VehicleCommand, VehicleStatus
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from swarm_interfaces.action import ExecuteFlightPlan
from swarm_interfaces.msg import VehicleState

from torture_runner import verify_isolation, write_json

ARTIFACTS = Path('/artifacts')
NAMESPACE = '/solo_test'
SERVICE_TIMEOUT_SEC = 40.0
FLIGHT_TIMEOUT_SEC = 165.0
PASSIVE_WINDOW_SEC = 3.0
APPLICATION_NODES = {'vehicle_control', 'mission_planner', 'mission_execution'}
FORBIDDEN_MODE = VehicleStatus.NAVIGATION_STATE_AUTO_MISSION
UNSUPPORTED = {'GPS-08', 'GPS-09'}
POSE_SAMPLE_PATTERN = re.compile(
    r'position\s*\{\s*x:\s*([-+\d.eE]+)\s*y:\s*([-+\d.eE]+)\s*z:\s*([-+\d.eE]+)\s*\}'
)


class SitlObserver(Node):
    """Record independent firmware state, application progress, and command traffic."""

    def __init__(self, events: TextIO) -> None:
        super().__init__('sitl_observer')
        self.events = events
        self.state: VehicleState | None = None
        self.status: VehicleStatus | None = None
        self.counts: Counter[str] = Counter()
        self.modes: set[int] = set()
        self.command_systems: set[int] = set()
        self.steps: list[str] = []
        self.complete_steps = 0
        self.first_step_sec: dict[str, float] = {}
        qos = QoSProfile(
            depth=50, reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )
        self.create_subscription(VehicleStatus, '/fmu/out/vehicle_status_v1', self.on_status, qos)
        self.create_subscription(VehicleState, NAMESPACE + '/vehicle_state', self.on_state, 20)
        mission = NAMESPACE + '/mission_execution/execute_flight_plan'
        self.client = ActionClient(self, ExecuteFlightPlan, mission)
        self.create_subscription(
            ExecuteFlightPlan.Impl.FeedbackMessage, mission + '/_action/feedback',
            self.on_feedback, 20,
        )
        self.create_subscription(VehicleCommand, '/fmu/in/vehicle_command', self.on_command, qos)
        self.create_subscription(OffboardControlMode, '/fmu/in/offboard_control_mode', self.on_heartbeat, qos)
        self.create_subscription(TrajectorySetpoint, '/fmu/in/trajectory_setpoint', self.on_setpoint, qos)

    def observe(self, kind: str, value: object) -> None:
        """Flush monotonic-clock evidence before the next state transition."""
        self.counts[kind] += 1
        self.events.write(json.dumps({
            'monotonic_ns': time.monotonic_ns(), 'kind': kind, 'value': ros_value_to_json(value),
        }) + '\n')
        self.events.flush()

    def on_state(self, state: VehicleState) -> None:
        """Retain the application state independently of mission feedback."""
        self.state = state
        self.observe('state', state)

    def on_status(self, status: VehicleStatus) -> None:
        """Observe PX4 mode transitions and health separately from application state."""
        self.status = status
        self.modes.add(status.nav_state)
        self.observe('px4_status', status)

    def on_command(self, command: VehicleCommand) -> None:
        """Record addressed DDS commands without participating in control."""
        self.command_systems.add(command.target_system)
        self.observe('command', command)

    def on_heartbeat(self, message: OffboardControlMode) -> None:
        """Observe Offboard proof-of-life traffic."""
        self.observe('heartbeat', message)

    def on_setpoint(self, message: TrajectorySetpoint) -> None:
        """Observe trajectory setpoints."""
        self.observe('setpoint', message)

    def on_feedback(self, message: ExecuteFlightPlan.Impl.FeedbackMessage) -> None:
        """Record completed steps and their first time for ordering and hold checks."""
        feedback = message.feedback
        step = feedback.current_step_id
        if step and (not self.steps or self.steps[-1] != step):
            self.steps.append(step)
            self.first_step_sec.setdefault(step, time.monotonic())
        self.complete_steps = max(self.complete_steps, feedback.completed_steps)
        self.observe('feedback', message)

    def spin_until(self, predicate: Callable[[], bool], timeout_sec: float) -> bool:
        """Spin the observer for a bounded time without using simulator time for deadlines."""
        deadline = time.monotonic() + timeout_sec
        while not predicate() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
        return predicate()


def audit_transport(binary_directory: Path, stage: str) -> None:
    """Capture live PX4 link/mode/parameter evidence and kernel UDP sockets."""
    commands: tuple[tuple[str, ...], ...] = (
        ('mavlink', 'status'),
        ('uxrce_dds_client', 'status'),
        ('commander', 'status'),
        ('listener', 'vehicle_status'),
        ('listener', 'vehicle_local_position'),
        ('param', 'show', 'NAV_DLL_ACT'),
        ('param', 'show', 'COM_OF_LOSS_T'),
        ('param', 'show', 'COM_OBL_RC_ACT'),
    )
    results: dict[str, dict[str, int | str]] = {}
    for module, *arguments in commands:
        completed = subprocess.run(
            [str(binary_directory / f'px4-{module}'), *arguments], capture_output=True,
            text=True, timeout=4.0, check=False,
        )
        results[' '.join((module, *arguments))] = {
            'exit_code': completed.returncode,
            'stdout': completed.stdout,
            'stderr': completed.stderr,
        }
    udp = Path('/proc/net/udp').read_text(encoding='utf-8')
    (ARTIFACTS / f'{stage}-udp.txt').write_text(udp, encoding='utf-8')
    write_json(ARTIFACTS / f'{stage}-transport.json', results)
    link = results['mavlink status']
    connected = results['uxrce_dds_client status']
    if link['exit_code'] != 1 or str(link['stdout']).strip() or str(link['stderr']).strip():
        raise RuntimeError('PX4 did not confirm zero active MAVLink instances')
    if connected['exit_code'] != 0 or 'Running, connected' not in str(connected['stdout']):
        raise RuntimeError('PX4 did not confirm an active XRCE-DDS connection')


def shutdown(process: subprocess.Popen[bytes]) -> None:
    """Reap one direct process with bounded SIGINT and escalation."""
    if process.poll() is not None:
        return
    process.send_signal(signal.SIGINT)
    try:
        process.wait(timeout=8.0)
    except subprocess.TimeoutExpired:
        process.kill()
        process.wait(timeout=3.0)
        raise RuntimeError('Process did not shut down gracefully') from None


def require_passive(observer: SitlObserver) -> None:
    """Fail on any command, proof-of-life, or setpoint captured after startup."""
    observer.spin_until(lambda: False, PASSIVE_WINDOW_SEC)
    assert not any(observer.counts[name] for name in ('command', 'heartbeat', 'setpoint')), observer.counts
    assert FORBIDDEN_MODE not in observer.modes


def airborne(observer: SitlObserver) -> bool:
    """Detect real Offboard flight from independently supplied application state."""
    state = observer.state
    return state is not None and state.armed and state.offboard and not state.landed


def physical_visits() -> dict[str, int]:
    """Score independent Gazebo positions in route order using fixture tolerances."""
    profile = json.loads((ARTIFACTS / 'vip_windy_solo_v1.json').read_text(encoding='utf-8'))
    pose_log = (ARTIFACTS / 'console' / 'independent-pose.log').read_text(encoding='utf-8')
    pose_samples = [tuple(map(float, match)) for match in POSE_SAMPLE_PATTERN.findall(pose_log)]
    if not pose_samples:
        raise RuntimeError('Gazebo odometry yielded no independent position samples')
    pad_east_m, pad_north_m, _height = map(float, os.environ['PX4_GZ_MODEL_POSE'].split(','))
    north_leg_m = json.loads((ARTIFACTS / 'expected.json').read_text(encoding='utf-8'))['north_leg_m']
    gates = ((0.0, 3.0), (north_leg_m, 3.0), (0.0, 3.0), (0.0, 0.0))
    visits: dict[str, int] = {}
    gate_index = 0
    for sample_index, (east, north, altitude) in enumerate(pose_samples):
        north_offset = north - pad_north_m
        east_offset = east - pad_east_m
        assert profile['minimum_east_m'] <= east_offset <= profile['maximum_east_m']
        assert profile['minimum_north_m'] <= north_offset <= profile['maximum_north_m']
        target_north, target_altitude = gates[gate_index]
        if (
            math.hypot(east_offset, north_offset - target_north) <= profile['horizontal_arrival_tolerance_m']
            and abs(altitude - target_altitude) <= profile['vertical_arrival_tolerance_m']
        ):
            visits[str(gate_index + 1)] = sample_index
            gate_index += 1
            if gate_index == len(gates):
                return visits
    raise AssertionError(f'independent route gate visits {visits}, observed {len(pose_samples)} poses')


def run_scenario(observer: SitlObserver, mode: str, application: subprocess.Popen[bytes]) -> None:
    """Execute the selected case after checking its positive preconditions."""
    if mode == 'passive':
        require_passive(observer)
        return
    plan = ARTIFACTS / ('dual.geojson' if mode == 'dual' else 'solo.geojson')
    if mode == 'wrong-id':
        plan = ARTIFACTS / 'wrong-id.geojson'
        plan.write_text(
            (ARTIFACTS / 'solo.geojson').read_text(encoding='utf-8').replace('"uav_1"', '"uav_2"'),
            encoding='utf-8',
        )
    is_rejection = mode in {'dual', 'wrong-id'}
    if not is_rejection and not observer.spin_until(
        lambda: (
            observer.status is not None and observer.status.pre_flight_checks_pass
            and observer.state is not None and observer.state.global_position_valid
            and observer.state.landed and not observer.state.armed
        ),
        SERVICE_TIMEOUT_SEC,
    ):
        raise RuntimeError('Stock PX4 never reported grounded geographic and preflight readiness')
    executable = Path(get_package_prefix('mission_planner')) / 'lib/mission_planner/submit_flight_plan'
    command = [str(executable), str(plan), '--namespace', NAMESPACE]
    write_json(ARTIFACTS / 'submission-command.json', command)
    with ExitStack() as resources:
        log = resources.enter_context((ARTIFACTS / 'console' / 'file-submission.log').open('wb'))
        submission = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT)
        resources.callback(shutdown, submission)
        if is_rejection:
            if not observer.spin_until(lambda: submission.poll() is not None, SERVICE_TIMEOUT_SEC):
                raise RuntimeError('Rejection did not return within the service timeout')
            assert submission.returncode == 1
            require_passive(observer)
            reason = (ARTIFACTS / 'console' / 'file-submission.log').read_text(encoding='utf-8').lower()
            expected = r'multi.vehicle|multiple vehicle|one vehicle|one assignment' if mode == 'dual' else r'assign|wrong.vehicle'
            assert re.search(expected, reason), reason
            return
        if mode in {'FT-06', 'GPS-11'}:
            if not observer.spin_until(lambda: airborne(observer) and 'solo_north' in observer.steps, 40.0):
                raise RuntimeError('Fault precondition failed to reach active outbound navigation')
            observer.observe('fault', mode)
            if mode == 'FT-06':
                submission.send_signal(signal.SIGINT)
            else:
                shutdown(application)
            if not observer.spin_until(lambda: submission.poll() is not None, 65.0):
                raise AssertionError('Fault did not produce a bounded terminal client outcome')
            assert submission.returncode == 1
            if mode == 'GPS-11':
                raise RuntimeError('Independent firmware fallback requires an approved recovery profile')
            return
        if not observer.spin_until(lambda: submission.poll() is not None, FLIGHT_TIMEOUT_SEC):
            raise AssertionError('Solo file submission exceeded its wall-time budget')
        assert submission.returncode == 0
        expected = [step['feature_id'] for step in json.loads(
            (ARTIFACTS / 'expected.json').read_text(encoding='utf-8')
        )['steps']]
        assert observer.steps == expected, observer.steps
        assert observer.complete_steps == len(expected), observer.complete_steps
        assert observer.first_step_sec['solo_return'] - observer.first_step_sec['solo_hold'] >= 5.0
        assert observer.spin_until(
            lambda: (
                observer.state is not None and observer.state.landed
                and not observer.state.armed and not observer.state.offboard
            ),
            3.0,
        )
        write_json(ARTIFACTS / 'independent-visits.json', physical_visits())
        assert observer.command_systems == {1}
        assert VehicleStatus.NAVIGATION_STATE_OFFBOARD in observer.modes
        assert FORBIDDEN_MODE not in observer.modes


def main() -> int:
    """Observe a single isolated PX4 run and write a machine-readable verdict."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('scenario')
    parser.add_argument('px4_pid', type=int)
    parser.add_argument('binary_directory', type=Path)
    arguments = parser.parse_args()
    verify_isolation('41')
    verdict: dict[str, object] = {'scenario': arguments.scenario, 'status': 'ERROR'}
    try:
        with ExitStack() as resources:
            rclpy.init()
            resources.callback(rclpy.shutdown)
            observer = SitlObserver(resources.enter_context(
                (ARTIFACTS / 'dds-timeline.jsonl').open('w', encoding='utf-8')
            ))
            resources.callback(observer.destroy_node)
            command = [
                'ros2', 'launch', 'drone_bringup', 'single_vehicle.launch.py',
                f'namespace:={NAMESPACE}', 'vehicle_id:=uav_1', 'px4_topic_prefix:=/fmu',
                f'enable_flight_commands:={"false" if arguments.scenario == "passive" else "true"}',
            ]
            write_json(ARTIFACTS / 'launch-command.json', command)
            log = resources.enter_context((ARTIFACTS / 'console' / 'application.log').open('wb'))
            application = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT)
            resources.callback(shutdown, application)
            if not observer.spin_until(
                lambda: (
                    observer.client.server_is_ready() and observer.status is not None
                    and observer.status.system_id == 1 and observer.state is not None
                ),
                SERVICE_TIMEOUT_SEC,
            ):
                raise RuntimeError('PX4 DDS status or application action discovery unavailable')
            discovered = [
                name for name, namespace in observer.get_node_names_and_namespaces()
                if namespace == NAMESPACE
            ]
            assert len(discovered) == len(APPLICATION_NODES) and set(discovered) == APPLICATION_NODES
            os.kill(arguments.px4_pid, 0)
            audit_transport(arguments.binary_directory, 'start')
            try:
                if arguments.scenario in UNSUPPORTED:
                    verdict['status'] = 'UNSUPPORTED'
                    raise RuntimeError('No validated simulator-only fault injection for this scenario')
                run_scenario(observer, arguments.scenario, application)
            finally:
                verdict['dds_counts'] = dict(observer.counts)
                verdict['px4_modes'] = sorted(observer.modes)
                verdict['observed_steps'] = observer.steps
                audit_transport(arguments.binary_directory, 'finish')
        verdict['status'] = 'PASS'
    except AssertionError as error:
        verdict['status'] = 'FAIL'
        verdict['message'] = str(error)
    except (OSError, RuntimeError, subprocess.TimeoutExpired) as error:
        verdict['message'] = str(error)
    finally:
        write_json(ARTIFACTS / 'verdict.json', verdict)
        print(json.dumps(verdict), flush=True)
    return {'PASS': 0, 'FAIL': 1}.get(str(verdict['status']), 2)


if __name__ == '__main__':
    raise SystemExit(main())
