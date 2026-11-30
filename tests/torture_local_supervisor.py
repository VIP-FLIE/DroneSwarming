# Copyright 2026 DroneSwarming maintainers.
"""Supply a local supervision peer for synthetic executor action tests."""

from __future__ import annotations

import socket
import struct
import tempfile
import threading
from pathlib import Path

REQUEST = struct.Struct("!BBQ16s")
RESPONSE = struct.Struct("!BBQQ")
VERSION = 1
CLAIM, RENEW, RELEASE = range(1, 4)
DENIED, _PENDING, OWNED, RETAINED, RELEASED = range(1, 6)
POLL_SEC = 0.05


class LocalSupervisorPeer:
    """Serve exact local wire packets without launching a vehicle controller."""

    def __init__(self, epoch: int = 1) -> None:
        """Create one private pathname endpoint and start its peer thread."""
        self.epoch = epoch
        self.directory = tempfile.TemporaryDirectory(prefix="drone-supervisor-")
        self.path = str(Path(self.directory.name) / "controller.sock")
        self.stop = threading.Event()
        self.claimed = threading.Event()
        self.renewals_enabled = threading.Event()
        self.renewals_enabled.set()
        self.listener = socket.socket(socket.AF_UNIX, socket.SOCK_SEQPACKET)
        self.listener.bind(self.path)
        self.listener.listen(1)
        self.listener.settimeout(POLL_SEC)
        self.thread = threading.Thread(target=self.serve)
        self.thread.start()

    def serve(self) -> None:
        """Handle one accepted local connection at a time."""
        while not self.stop.is_set():
            try:
                connection, _ = self.listener.accept()
            except TimeoutError:
                continue
            with connection:
                connection.settimeout(POLL_SEC)
                self.exchange(connection)

    def exchange(self, connection: socket.socket) -> None:
        """Track sequence and goal identity for the current synthetic grant."""
        goal: bytes | None = None
        previous_sequence = 0
        while not self.stop.is_set():
            try:
                packet = connection.recv(REQUEST.size + 1)
            except TimeoutError:
                continue
            if len(packet) != REQUEST.size:
                return
            version, operation, sequence, child = REQUEST.unpack(packet)
            if version != VERSION or sequence <= previous_sequence:
                return
            previous_sequence = sequence
            phase = DENIED
            if operation == CLAIM:
                goal = child
                phase = OWNED
                self.claimed.set()
            elif operation == RENEW and goal == child:
                if not self.renewals_enabled.is_set():
                    continue
                phase = RETAINED
            elif operation == RELEASE and goal == child:
                goal = None
                phase = RELEASED
            try:
                connection.sendall(RESPONSE.pack(VERSION, phase, sequence, self.epoch))
            except OSError:
                return

    def close(self) -> None:
        """Wait for the peer to leave its bounded socket wait and unlink the endpoint."""
        self.stop.set()
        self.thread.join(timeout=1.0)
        self.listener.close()
        self.directory.cleanup()
        if self.thread.is_alive():
            message = "Synthetic supervisor did not stop"
            raise RuntimeError(message)
