# Copyright 2026 DroneSwarming maintainers.
"""Read local operator intent and persist one-shot dispatch claims."""

from __future__ import annotations

import fcntl
import os
import stat
from enum import StrEnum
from typing import TYPE_CHECKING

from swarm_coordination.local_sortie import TakeoffAdmission

if TYPE_CHECKING:
    from pathlib import Path

_TAKEOFF_ADMISSION = 'takeoff.admission-observed'


class GroundIntent(StrEnum):
    """Name an operator's local marker file."""

    TAKEOFF = 'takeoff'
    LAND = 'land'


class GroundIntentDirectory:
    """Limit intent to the local account that owns the private sortie directory."""

    def __init__(self, directory: Path) -> None:
        """Open the existing private directory without following its final symlink."""
        self._directory = os.open(directory, os.O_RDONLY | os.O_DIRECTORY | os.O_NOFOLLOW)
        permissions = os.fstat(self._directory)
        if permissions.st_uid != os.geteuid() or permissions.st_mode & (
            stat.S_IRWXG | stat.S_IRWXO
        ):
            self.close()
            message = 'sortie directory must belong to the coordinator account and be private'
            raise PermissionError(message)
        try:
            fcntl.flock(self._directory, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except OSError:
            self.close()
            raise

    def close(self) -> None:
        """Release the directory descriptor."""
        os.close(self._directory)

    def requested(self, intent: GroundIntent) -> bool:
        """Read presence of a regular marker written by the local operator."""
        try:
            marker = os.stat(intent.value, dir_fd=self._directory, follow_symlinks=False)
        except FileNotFoundError:
            return False
        return stat.S_ISREG(marker.st_mode) and marker.st_uid == os.geteuid()

    def acknowledge(self, intent: GroundIntent) -> None:
        """Consume the request marker after processing the current local decision."""
        try:
            os.unlink(intent.value, dir_fd=self._directory)
        except FileNotFoundError:
            return

    def dispatched(self, intent: GroundIntent) -> bool:
        """Recover a dispatch claim written before the preceding ROS send."""
        return self._marker_exists(f'{intent.value}.dispatched')

    def takeoff_admission(self) -> TakeoffAdmission:
        """Recover one-shot dispatch and its correlated admission response."""
        if not self.dispatched(GroundIntent.TAKEOFF):
            return TakeoffAdmission.UNREQUESTED
        if self._marker_exists(_TAKEOFF_ADMISSION):
            return TakeoffAdmission.OBSERVED
        return TakeoffAdmission.UNRESOLVED

    def claim(self, intent: GroundIntent) -> bool:
        """Persist a one-shot dispatch claim before starting the ROS side effect."""
        return self._create_marker(f'{intent.value}.dispatched')

    def record_admission(self) -> None:
        """Persist receipt of the public executor's correlated goal response."""
        self._create_marker(_TAKEOFF_ADMISSION)

    def _marker_exists(self, name: str) -> bool:
        """Check for a durable marker within the locked local directory."""
        try:
            os.stat(name, dir_fd=self._directory, follow_symlinks=False)
        except FileNotFoundError:
            return False
        return True

    def _create_marker(self, name: str) -> bool:
        """Create a unique marker and persist its directory entry."""
        try:
            descriptor = os.open(
                name, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600, dir_fd=self._directory
            )
        except FileExistsError:
            return False
        os.close(descriptor)
        os.fsync(self._directory)
        return True
