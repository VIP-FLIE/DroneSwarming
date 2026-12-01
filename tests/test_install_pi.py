"""Exercise the Pi installer's resume behavior with simulated system commands."""

from __future__ import annotations

import os
import shutil
import subprocess
import tempfile
import unittest
from pathlib import Path

REPOSITORY_ROOT = Path(__file__).resolve().parents[1]

SYSTEM_COMMANDS = r"""#!/usr/bin/env bash
set -euo pipefail
root="$PI_TEST_ROOT"
command_name="${0##*/}"
record() {
    printf '%s\n' "$*" >> "$root/operations"
}
create_file() {
    mkdir -p -- "$(dirname -- "$1")"
    printf '%s\n' "${2:-}" > "$1"
}
case "$command_name:${1:-}" in
    sudo:-v | apt-cache:show | ldconfig: | ros2:pkg)
        ;;
    sudo:*)
        exec "$@"
        ;;
    systemd-detect-virt:*)
        exit 1
        ;;
    dpkg:--print-architecture)
        printf 'arm64\n'
        ;;
    dpkg-query:*)
        [[ -f "$root/apt/${!#}" ]] && printf installed
        ;;
    apt-get:indextargets)
        for suite in noble noble-updates noble-backports; do
            printf '%s main Ubuntu\n%s universe Ubuntu\n' "$suite" "$suite"
        done
        ;;
    apt-get:*)
        operation= options=()
        for argument in "$@"; do
            case "$argument" in
                update | install) operation="$argument" ;;
                -*) ;;
                *) [[ "$operation" != install ]] || options+=("$argument") ;;
            esac
        done
        record apt "$operation" "${options[@]}"
        for package in "${options[@]}"; do create_file "$root/apt/$package"; done
        ;;
    git:clone)
        origin="${@: -2:1}"
        destination="${!#}"
        record "clone $origin"
        create_file "$destination/.git/origin" "$origin"
        create_file "$destination/input" "$origin"
        ;;
    git:-C)
        case "$3" in
            config) cat "$2/.git/origin" ;;
            rev-parse)
                if [[ "$2" == */drone-mavsdk.*/source ]]; then
                    sed -n 's/^MAVSDK_SOURCE_REVISION=//p' "$root/checkout/.env"
                else
                    printf '%040d\n' 1
                fi
                ;;
            status) ;;
            *) exit 2 ;;
        esac
        ;;
    cmake:*)
        target=agent
        if [[ "$*" == *'/drone-mavsdk.'* ]]; then target=mavsdk; fi
        case "$1" in
            -S) mkdir -p -- "$4" ;;
            --build) record "build $target" ;;
            --install)
                record "install $target"
                if [[ "$target" == mavsdk ]]; then
                    library="$root/usr/local/lib/libmavsdk.so"
                    create_file "$library" "MAVSDK"
                    printf '%s' "$library" > "$2/install_manifest.txt"
                else
                    executable="$root/usr/local/bin/MicroXRCEAgent"
                    create_file "$executable" "MicroXRCEAgent"
                    chmod +x "$executable"
                fi
                ;;
            *) exit 2 ;;
        esac
        ;;
    rosdep:init)
        record 'rosdep init'
        create_file "$root/etc/ros/rosdep/sources.list.d/20-default.list"
        ;;
    rosdep:check)
        [[ -f "$root/rosdeps-installed" ]]
        ;;
    rosdep:update)
        record 'rosdep update'
        ;;
    rosdep:install)
        record 'rosdep install'
        create_file "$root/rosdeps-installed"
        ;;
    colcon:build)
        mkdir -p build
        create_file install/setup.bash
        create_file install/local_setup.bash
        if [[ "$PWD" == "$HOME/px4_ros2" ]]; then
            record 'build px4_msgs'
            create_file install/px4_msgs/share/px4_msgs/cmake/px4_msgsConfig.cmake
        else
            record 'build DroneSwarming'
            create_file install/drone_bringup/share/ament_index/resource_index/packages/drone_bringup
            create_file install/swarm_coordination/share/ament_index/resource_index/packages/swarm_coordination
            for package in vehicle_control mission_execution; do
                executable="install/$package/lib/$package/${package}_node"
                create_file "$executable" "$package"
                chmod +x "$executable"
            done
            [[ ! -f "$root/fail-application-build" ]] || exit 43
        fi
        ;;
    ldd:*)
        printf 'all libraries available\n'
        ;;
    *)
        printf 'Unexpected %s invocation\n' "$command_name" >&2
        exit 2
        ;;
esac
"""


class TestInstallPi(unittest.TestCase):
    """Run both installers with isolated platform paths and a simulated package database."""

    def setUp(self) -> None:
        """Redirect platform checks and system writes into a temporary directory."""
        temporary = tempfile.TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        self.root = Path(temporary.name)
        self.checkout = self.root / 'checkout'
        for directory in ('bin', 'etc', 'home', 'checkout/scripts', 'checkout/src', 'opt/ros/jazzy'):
            (self.root / directory).mkdir(parents=True)
        self.environment = {
            'HOME': str(self.root / 'home'),
            'PATH': f'{self.root}/bin:{os.environ["PATH"]}',
            'PI_TEST_ROOT': str(self.root),
        }
        (self.root / 'etc/os-release').write_text('ID=ubuntu\nVERSION_ID=24.04\n', encoding='utf-8')
        (self.root / 'opt/ros/jazzy/setup.bash').touch()
        shutil.copyfile(REPOSITORY_ROOT / '.env', self.checkout / '.env')
        for script in ('install-pi', 'install-mavsdk-pi'):
            original = (REPOSITORY_ROOT / 'scripts' / script).read_text(encoding='utf-8')
            for path in ('/etc/', '/opt/ros/', '/usr/local/', '/.dockerenv', '/run/.containerenv'):
                original = original.replace(path, f'{self.root}{path}')
            original = (
                original.replace('((EUID == 0))', '((0))')
                .replace('"$EUID" -ne 0', '0 -ne 0')
                .replace('/tmp/drone-mavsdk.', f'{self.root}/drone-mavsdk.')
            )
            (self.checkout / 'scripts' / script).write_text(original, encoding='utf-8')
        mock = self.root / 'commands'
        mock.write_text(SYSTEM_COMMANDS, encoding='utf-8')
        mock.chmod(0o755)
        for command in ('apt-cache', 'apt-get', 'cmake', 'colcon', 'curl', 'dpkg', 'dpkg-query', 'git',
                        'ldconfig', 'ldd', 'ros2', 'rosdep', 'sudo', 'systemd-detect-virt'):
            (self.root / 'bin' / command).symlink_to(mock)

    def run_installer(self, expected_status: int = 0) -> list[str]:
        """Run the installer entry point and return the system mutations it requested."""
        operations = self.root / 'operations'
        operations.write_text('', encoding='utf-8')
        result = subprocess.run(
            ['bash', 'scripts/install-pi'],
            cwd=self.checkout,
            env=self.environment,
            capture_output=True,
            check=False,
            text=True,
            timeout=15,
        )
        self.assertEqual(result.returncode, expected_status, result.stdout + result.stderr)
        return operations.read_text(encoding='utf-8').splitlines()

    def test_resumes_after_application_build_failure(self) -> None:
        """Retry the failed build and reuse all earlier stages on the next invocation."""
        failure = self.root / 'fail-application-build'
        failure.touch()
        first_operations = self.run_installer(expected_status=43)
        self.assertIn('apt install ca-certificates curl', first_operations)
        self.assertIn('install mavsdk', first_operations)
        self.assertIn('install agent', first_operations)
        self.assertIn('rosdep install', first_operations)
        self.assertIn('build px4_msgs', first_operations)

        failure.unlink()
        self.assertEqual(self.run_installer(), ['build DroneSwarming'])
        self.assertEqual(self.run_installer(), [])

    def test_rebuilds_when_inputs_or_outputs_change(self) -> None:
        """Invalidate the affected build when source, options, or artifacts change."""
        self.run_installer()
        (self.checkout / 'src/new file.cpp').touch()
        self.assertEqual(self.run_installer(), ['build DroneSwarming'])

        configuration = self.checkout / '.env'
        original = configuration.read_text(encoding='utf-8')
        configuration.write_text(
            original.replace('DRONE_LOG_MIN_SEVERITY=DEBUG', 'DRONE_LOG_MIN_SEVERITY=INFO'),
            encoding='utf-8',
        )
        self.assertEqual(self.run_installer(), ['build DroneSwarming'])

        (self.root / 'usr/local/lib/libmavsdk.so').unlink()
        self.assertEqual(self.run_installer(), [
            'clone https://github.com/mavlink/MAVSDK.git', 'build mavsdk', 'install mavsdk',
        ])

        previous = configuration.read_text(encoding='utf-8')
        revision = next(line for line in previous.splitlines() if line.startswith('MAVSDK_SOURCE_REVISION='))
        configuration.write_text(
            previous.replace(revision, f'MAVSDK_SOURCE_REVISION={"1" * 40}'), encoding='utf-8',
        )
        self.assertEqual(self.run_installer(), [
            'clone https://github.com/mavlink/MAVSDK.git', 'build mavsdk', 'install mavsdk', 'build DroneSwarming',
        ])

        (self.checkout / 'install/vehicle_control/lib/vehicle_control/vehicle_control_node').unlink()
        self.assertEqual(self.run_installer(), ['build DroneSwarming'])

        shutil.rmtree(self.checkout / 'install/swarm_coordination')
        self.assertEqual(self.run_installer(), ['build DroneSwarming'])
        self.assertEqual(self.run_installer(), [])

    def test_reinstalls_only_missing_apt_packages(self) -> None:
        """Restore a missing package while reusing completed builds."""
        self.run_installer()
        (self.root / 'apt/curl').unlink()
        self.assertEqual(self.run_installer(), ['apt update', 'apt install curl'])


if __name__ == '__main__':
    unittest.main()
