# Copyright 2026 DroneSwarming maintainers.
"""Offer bounded synthetic load while a separate ROS executor drains replies."""

from __future__ import annotations

import time
from dataclasses import dataclass
from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from collections.abc import Callable

    from rclpy.task import Future

    from harness import Harness

MAXIMUM_IN_FLIGHT = 8
REPLY_BUDGET_SEC = 1.0
POLL_SEC = 0.001


@dataclass(frozen=True)
class OfferedLoad:
    """Describe the offered request count, rate, and application payload."""

    requests: int
    rate_hz: int
    payload_bytes: int


def offered_burst[Reply](
    harness: Harness,
    workload: OfferedLoad,
    submit: Callable[[int], Future[Reply]],
) -> list[Reply]:
    """Pace requests, cap unresolved futures, and require a timely reply per request."""
    started_ns = time.monotonic_ns()
    interval_ns = 1_000_000_000 // workload.rate_hz
    next_request_ns = started_ns
    sent = 0
    pending: dict[int, tuple[Future[Reply], float]] = {}
    replies: dict[int, Reply] = {}
    peak_in_flight = 0
    harness.record_event(
        'burst_started',
        rate_hz=workload.rate_hz,
        requests=workload.requests,
        payload_bytes=workload.payload_bytes,
        maximum_in_flight=MAXIMUM_IN_FLIGHT,
        reply_budget_sec=REPLY_BUDGET_SEC,
    )
    try:
        while len(replies) < workload.requests:
            observed_sec = time.monotonic()
            for request_id, (future, deadline_sec) in list(pending.items()):
                if observed_sec >= deadline_sec:
                    message = f'Burst request {request_id} exceeded {REPLY_BUDGET_SEC} s'
                    raise AssertionError(message)
                if future.done():
                    replies[request_id] = future.result()
                    del pending[request_id]
                    harness.record_event(
                        'burst_client_completed',
                        request_id=request_id,
                        latency_sec=observed_sec - (deadline_sec - REPLY_BUDGET_SEC),
                    )
            now_ns = time.monotonic_ns()
            if (
                sent < workload.requests
                and len(pending) < MAXIMUM_IN_FLIGHT
                and now_ns >= next_request_ns
            ):
                request_id = sent + 1
                deadline_sec = time.monotonic() + REPLY_BUDGET_SEC
                harness.record_event('burst_request_created', request_id=request_id)
                pending[request_id] = (submit(request_id), deadline_sec)
                sent += 1
                peak_in_flight = max(peak_in_flight, len(pending))
                next_request_ns = now_ns + interval_ns
            if len(replies) < workload.requests:
                time.sleep(POLL_SEC)
    finally:
        for future, _ in pending.values():
            future.cancel()
        harness.record_event(
            'burst_finished',
            requests_sent=sent,
            replies=len(replies),
            elapsed_sec=(time.monotonic_ns() - started_ns) / 1_000_000_000,
            peak_in_flight=peak_in_flight,
        )
    return [replies[index] for index in range(1, workload.requests + 1)]
