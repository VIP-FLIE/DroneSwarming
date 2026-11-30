# Copyright 2026 DroneSwarming maintainers.
"""Verify transaction stage accounting without ROS or a live endpoint."""

import unittest

from rmw_summary import summarize

ENDPOINT = '/planner/plan_flight'


class TraceSummaryTest(unittest.TestCase):
    """Exercise independent request, publication, and reply gaps."""

    def test_first_missing_boundary_is_reported(self) -> None:
        """Attribute each incomplete sequence to the last observed transition."""
        observations = {
            'request_sent': [1, 2, 3, 4],
            'request_taken': [2, 3, 4],
            'response_sent': [3, 4],
            'response_taken': [4],
        }
        rows = [
            f'{stage}\t{time_ns}\t1\t{ENDPOINT}\t{sequence}\t0\t1\t0\t0'
            for time_ns, (stage, sequences) in enumerate(observations.items(), start=1)
            for sequence in sequences
        ]
        summary = summarize(rows, ENDPOINT)
        self.assertEqual(
            summary['missing'],
            {'request_taken': [1], 'response_sent': [2], 'response_taken': [3]},
        )
        self.assertEqual(
            summary['counts'],
            {'request_sent': 4, 'request_taken': 3, 'response_sent': 2, 'response_taken': 1},
        )

    def test_two_publishers_cannot_share_one_sequence_ledger(self) -> None:
        """Reject ambiguous traces with duplicate sequence IDs on one endpoint."""
        rows = [f'request_sent\t3\t{pid}\t{ENDPOINT}\t1\t0\t1\t0\t0' for pid in (11, 22)]
        with self.assertRaisesRegex(ValueError, 'duplicate sequence 1'):  # noqa: PT027
            summarize(rows, ENDPOINT)


if __name__ == '__main__':
    unittest.main()
