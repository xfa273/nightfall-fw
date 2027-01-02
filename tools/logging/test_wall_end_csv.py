"""Decode bounded wall events without reinterpreting historical distances."""
from pathlib import Path
import unittest

from analyze_wall_end_csv import (
    TraceData, WALL_END_RIGHT, WALL_END_LEFT, _path_edge_text, _wall_end_events,
)


def sample(packed, flags=0xC440, turn=False):
    return {"reserved_u16_0": str(flags), "reserved_u16_1": str(packed),
            "flags": "16" if turn else "4"}


class WallEdgeTest(unittest.TestCase):
    def test_pending_applied_and_limits(self):
        for packed, crossing, shift in [
            (0x7882, "+8.250", "+0.000"),
            (0x00E0, "+20.000", "-3.000"),
            (0xF018, "-5.000", "+3.000"),
            (0xB432, "-1.750", "+1.500"),
        ]:
            trace = TraceData(Path("synthetic.csv"), {}, [
                sample(packed | 0xFF00), sample(packed, turn=True)])
            self.assertEqual(_path_edge_text(trace, 0, WALL_END_RIGHT),
                             f" crossing_remaining={crossing}mm entry_shift={shift}mm")
            self.assertEqual(_wall_end_events(trace, [1]), [(0, WALL_END_RIGHT, 1)])

    def test_wide_shift(self):
        for packed, shift in [(0x0057, "-10.000"), (0x5057, "+0.000"),
                              (0x9157, "+8.125"), (0xA057, "+10.000")]:
            trace = TraceData(Path("test.csv"), {}, [
                sample(0xFF57, 0xDC40), sample(packed, 0xDC40, turn=True)])
            self.assertEqual(_path_edge_text(trace, 0, WALL_END_RIGHT),
                             f" crossing_remaining=+2.875mm entry_shift={shift}mm edge_source=pulse")
        for packed, flags in [(0xA157, 0xCC40), (0x9157, 0xC440)]:
            trace = TraceData(Path("test.csv"), {}, [
                sample(0xFF57, 0xCC40), sample(packed, flags)])
            self.assertIn("unconfirmed", _path_edge_text(trace, 0, WALL_END_RIGHT))

    def test_pulse_marker(self):
        for flags, side in [(0xD440, WALL_END_RIGHT), (0xE480, WALL_END_LEFT)]:
            trace = TraceData(Path("test.csv"), {}, [sample(0xFF70, flags), sample(0xD270, flags)])
            self.assertEqual(_path_edge_text(trace, 0, side),
                             " crossing_remaining=+6.000mm entry_shift=+2.250mm edge_source=pulse")
        for flags in (0xE440, 0x9440):
            trace = TraceData(Path("test.csv"), {}, [sample(0xD270, flags)])
            self.assertNotIn("pulse", _path_edge_text(trace, 0, WALL_END_RIGHT))

    def test_unconfirmed_and_legacy(self):
        trace = TraceData(Path("synthetic.csv"), {}, [
            sample(0xFF82), sample(0, flags=0x8400), sample(0x7882, turn=True),
            sample(0x7882, flags=0x8440)])
        self.assertIn("unconfirmed", _path_edge_text(trace, 0, WALL_END_RIGHT))
        self.assertEqual(_path_edge_text(trace, 3, WALL_END_RIGHT), "")
        self.assertEqual(_wall_end_events(trace, [2, 4])[-1], (2, WALL_END_RIGHT, 2))


if __name__ == "__main__":
    unittest.main()
