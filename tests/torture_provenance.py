# Copyright 2026 DroneSwarming maintainers.
"""Record synthetic test inputs, resolved packages and runtime artifacts."""

# ruff: noqa: INP001

from __future__ import annotations

import hashlib
import os
import sys
import time
import xml.etree.ElementTree as ET
from datetime import UTC, datetime
from pathlib import Path

PACKAGES = (
    'mission_execution',
    'mission_planner',
    'vehicle_control',
    'swarm_interfaces',
    'swarm_geometry',
    'px4_msgs',
    'rclpy',
    'rmw_fastrtps_cpp',
)
SOURCE_SUFFIXES = {
    '.action',
    '.c',
    '.cmake',
    '.cpp',
    '.hpp',
    '.msg',
    '.py',
    '.srv',
    '.toml',
    '.txt',
    '.xml',
}


def sha256_file(path: Path) -> str:
    """Hash a source, executable or library using bounded memory."""
    with path.open('rb') as stream:
        return hashlib.file_digest(stream, 'sha256').hexdigest()


def source_hashes(root: Path) -> dict[str, str]:
    """Hash the source and configuration files below a snapshot directory."""
    return {
        str(path.relative_to(root)): sha256_file(path)
        for path in sorted(root.rglob('*'))
        if path.suffix in SOURCE_SUFFIXES and path.is_file()
    }


def package_manifest() -> dict[str, object]:
    """Record the first ament match in overlay order and trace executable inputs."""
    prefixes = [
        Path(value) for value in os.environ.get('AMENT_PREFIX_PATH', '').split(os.pathsep) if value
    ]
    packages: dict[str, object] = {}
    for name in PACKAGES:
        for prefix in prefixes:
            marker = prefix / 'share' / 'ament_index' / 'resource_index' / 'packages' / name
            if not marker.is_file():
                continue
            manifest = prefix / 'share' / name / 'package.xml'
            files = [
                *(prefix / 'lib' / name).glob('*'),
                *(prefix / 'lib').glob(f'lib{name}*.so*'),
            ]
            packages[name] = {
                'version': ET.fromstring(manifest.read_bytes()).findtext('version'),  # noqa: S314
                'prefix': str(prefix),
                'files_sha256': {
                    str(path.relative_to(prefix)): sha256_file(path)
                    for path in sorted(files)
                    if path.is_file()
                },
            }
            break
    return packages


def provenance(suite_directory: Path) -> dict[str, object]:
    """Identify the exact suite, workspace snapshot, clock and selected middleware."""
    repository_root = suite_directory.parent.parent
    source_root = Path(os.environ.get('DRONE_TEST_SOURCE_ROOT', str(repository_root / 'src')))
    return {
        'revision': os.environ.get('DRONE_TEST_REVISION'),
        'worktree_dirty': os.environ.get('DRONE_TEST_DIRTY'),
        'image_id': os.environ.get('DRONE_TEST_IMAGE_ID'),
        'suite_sha256': source_hashes(suite_directory.parent),
        'source_sha256': source_hashes(source_root),
        'source_root': str(source_root),
        'command': [sys.executable, *sys.argv],
        'package_manifest': package_manifest(),
        'ament_prefix_path': os.environ.get('AMENT_PREFIX_PATH'),
        'python_path': os.environ.get('PYTHONPATH'),
        'ros_environment': {
            name: os.environ.get(name)
            for name in (
                'ROS_DISTRO',
                'ROS_DOMAIN_ID',
                'ROS_LOCALHOST_ONLY',
                'ROS_AUTOMATIC_DISCOVERY_RANGE',
                'ROS_STATIC_PEERS',
                'RMW_IMPLEMENTATION',
            )
        },
        'timestamp_utc': datetime.now(UTC).isoformat(),
        'monotonic_ns': time.monotonic_ns(),
    }
