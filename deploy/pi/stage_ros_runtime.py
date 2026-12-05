"""Project the locked Jazzy packages into a runtime-only ROS prefix."""

import hashlib
import shutil
import subprocess
from pathlib import Path

ROS_PREFIX = Path('/opt/ros/jazzy')
STAGING_ROOT = Path('/staged')
METADATA = STAGING_ROOT / 'usr/share/drone-swarming/build'
ROS_LOCK = Path('/tmp/ros-runtime-packages.tsv')
ROS_EXECUTABLES = {'bin/ros2', 'bin/_ros2_daemon'}


def is_runtime_path(path: Path) -> bool:
    """Select shared libraries, Python runtime, ROS setup and package resources."""
    relative_path = path.relative_to(ROS_PREFIX)
    top_directory = relative_path.parts[0]
    if len(relative_path.parts) == 1:
        return path.name.startswith(('setup.', 'local_setup.', '_local_setup_util.'))
    if top_directory == 'bin':
        return str(relative_path) in ROS_EXECUTABLES
    if top_directory == 'share':
        return 'cmake' not in relative_path.parts and path.suffix not in {'.cmake', '.em'}
    if top_directory not in {'lib', 'opt'}:
        return False
    if '__pycache__' in relative_path.parts:
        return False
    if 'rosidl_generator_py' in relative_path.parts:
        return path.name in {'__init__.py', 'import_type_support_impl.py'}
    return '.so' in path.suffixes or 'site-packages' in relative_path.parts


def stage_package(package: str, version: str) -> None:
    """Copy the runtime files from one exact installed Debian package revision."""
    installed_version = subprocess.check_output(
        ['dpkg-query', '-W', '-f=${Version}', package],
        text=True,
    )
    if installed_version != version:
        raise RuntimeError(
            f'{package} runtime pin is {version}, installed source is {installed_version}'
        )
    package_files = subprocess.check_output(['dpkg-query', '-L', package], text=True)
    for filename in package_files.splitlines():
        path = Path(filename)
        if path.is_relative_to(ROS_PREFIX) and path != ROS_PREFIX:
            if not path.is_dir() and is_runtime_path(path):
                destination = STAGING_ROOT / path.relative_to('/')
                destination.parent.mkdir(parents=True, exist_ok=True)
                shutil.copy2(path, destination, follow_symlinks=False)

    copyright_notice = Path('/usr/share/doc') / package / 'copyright'
    destination = STAGING_ROOT / copyright_notice.relative_to('/')
    destination.parent.mkdir(parents=True, exist_ok=True)
    shutil.copy2(copyright_notice, destination)


def main() -> None:
    """Record the source versions and hashes of the staged ROS files."""
    for row in ROS_LOCK.read_text().splitlines():
        package, version = row.split('\t', maxsplit=1)
        stage_package(package, version)
    METADATA.mkdir(parents=True)
    shutil.copy2(ROS_LOCK, METADATA / ROS_LOCK.name)
    staged_ros = STAGING_ROOT / ROS_PREFIX.relative_to('/')
    with (METADATA / 'ros-files.sha256').open('w') as manifest:
        for path in sorted(staged_ros.rglob('*')):
            if path.is_file() or path.is_symlink():
                with path.open('rb') as source_file:
                    digest = hashlib.file_digest(source_file, 'sha256').hexdigest()
                manifest.write(f'{digest}  /{path.relative_to(STAGING_ROOT)}\n')


if __name__ == '__main__':
    main()
