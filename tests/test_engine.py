"""Run with: python3 -m unittest discover -s tests -v"""
import math
import time
import threading
from unittest.mock import patch
import unittest

from engine import Engine, CONFIG, interpolate, map_svg_points


class TestPathMapping(unittest.TestCase):
    def test_negative_y_bounds(self):
        box = dict(CONFIG["default_drawing_box_mm"])
        points, lengths = map_svg_points([[0, 0], [100, 0], [100, 100]], box, 0.1)
        self.assertEqual(points[0], (110, -250))
        self.assertEqual(points[-1], (1110, -1250))
        self.assertAlmostEqual(lengths[-1], 2000)

    def test_reject_outside_margins(self):
        with self.assertRaises(ValueError):
            map_svg_points([[0, 0], [1, 1]], dict(x_min=0, x_max=800, y_min=-1000, y_max=0), 0.1)

    def test_interpolation(self):
        self.assertEqual(interpolate([(0, 0), (100, 0)], [0, 100], 25), [25, 0])

    def test_f10000_allowed_in_simulation(self):
        e = Engine()
        e.set_path([[0, 0], [100, 0]], e.box)
        e.start({"mode": "simulation", "sample_hz": 15, "sim_speed": 20, "feed_mm_min": 10000})
        try:
            self.assertEqual(e.feed, 10000)
        finally:
            e.stop()

    def test_f10001_rejected(self):
        e = Engine()
        e.set_path([[0, 0], [100, 0]], e.box)
        with self.assertRaisesRegex(ValueError, "10000"):
            e.start({"mode": "simulation", "feed_mm_min": 10001})

    def test_end_of_simulation(self):
        e = Engine()
        e.set_path([[0, 0], [100, 0]], e.box)
        e.start({"mode": "simulation", "sample_hz": 20, "sim_speed": 100, "feed_mm_min": 1000})
        time.sleep(0.10)
        s = e.state()
        self.assertTrue(s["playing"])
        self.assertGreaterEqual(s["samples_generated"], 1)
        self.assertEqual(s["commands_sent"], 0)
        e.stop()


class FakeDuet:
    connected = True

    def __init__(self, pos):
        self.pos = pos
        self.commands = []
        self.base = "http://fake-test-duet"

    def model(self):
        axes = []
        for letter, span in CONFIG["hard_limits_mm"].items():
            axes.append(dict(letter=letter, homed=True, acceleration=200, min=span[0], max=span[1],
                             machinePosition=self.pos[letter.lower()]))
        return {"state": {"status": "idle"}, "move": {"axes": axes}}

    def code(self, code, asynchronous=True):
        self.commands.append(code)
        if code.startswith("G53 G1"):
            for piece in code.split():
                if piece.startswith("X"):
                    self.pos["x"] = float(piece[1:])
                if piece.startswith("Y"):
                    self.pos["y"] = float(piece[1:])
        return ""


class TestDuetSafety(unittest.TestCase):
    def test_live_rejects_distant_start(self):
        e = Engine()
        e.set_path([[0, 0], [100, 100]], e.box)
        e.duet = FakeDuet({"x": 0, "y": 0, "z": -15})
        with self.assertRaisesRegex(ValueError, "Move manually to path start"):
            e.start({"mode": "live"})

    def test_live_positioning_before_clock_and_stop_during_approach(self):
        for cancel in (True, False):
            with self.subTest(cancel=cancel):
                e = Engine()
                e.set_path([[0, 0], [100, 0]], e.box)
                x, y = e.path[0]
                d = FakeDuet({"x": x - 20, "y": y, "z": -15})
                e.duet = d
                sent = threading.Event()
                def code(command, asynchronous=True):
                    d.commands.append(command)
                    if command.startswith("G53"):
                        sent.set()
                with patch.object(d, "code", side_effect=code):
                    e.start({"mode":"live", "move_to_start":True, "path_revision":e.path_revision})
                    try:
                        self.assertTrue(sent.wait(1))
                        self.assertTrue(e.state()["positioning"])
                        self.assertEqual(e.latest_t, 0)
                        self.assertEqual(e.samples_generated, 0)
                        self.assertEqual(d.commands, ["G21", "G90", f"G53 G1 X{x:.3f} Y{y:.3f} F600"])
                        if cancel:
                            e.stop()
                        d.pos["x"] = x
                        deadline = time.monotonic() + 1
                        while not cancel and e.samples_generated == 0 and time.monotonic() < deadline:
                            time.sleep(.01)
                        if cancel:
                            for worker in e.workers:
                                worker.join(1)
                            self.assertEqual(len(d.commands), 3)
                            self.assertEqual(e.samples_generated, 0)
                        else:
                            self.assertGreater(e.samples_generated, 0)
                            self.assertFalse(e.state()["positioning"])
                    finally:
                        e.stop()

    def test_previous_run_deadline_does_not_end_new_run(self):
        e = Engine()
        box = dict(x_min=410, x_max=430, y_min=-600, y_max=-580)
        e.set_path([[0, 0], [10, 0]], box)
        start = e.path[0]
        d = FakeDuet({"x": start[0], "y": start[1], "z": -15})
        e.duet = d
        # Regression: a previous completed stream left a stale deadline.
        e.finished_at = time.monotonic() - 120
        e.start({"mode": "live", "sim_speed": 20, "sample_hz": 30, "feed_mm_min": 1800})
        try:
            time.sleep(0.3)
            self.assertIsNone(e.finished_at)
            self.assertTrue(e.state()["playing"])
            self.assertGreater(e.state()["commands_sent"], 1)
            self.assertEqual(e.state()["error"], "")
        finally:
            e.stop()

    def test_live_only_xy(self):
        e = Engine()
        box = dict(x_min=410, x_max=430, y_min=-600, y_max=-580)
        e.set_path([[0, 0], [10, 0]], box)
        start = e.path[0]
        d = FakeDuet({"x": start[0], "y": start[1], "z": -15})
        e.duet = d
        e.start({"mode": "live", "sim_speed": 100, "sample_hz": 10, "feed_mm_min": 1200})
        time.sleep(0.35)
        e.stop()
        self.assertIn("G21", d.commands)
        self.assertIn("G90", d.commands)
        self.assertTrue(any(s.startswith("G53 G1 X") for s in d.commands))
        self.assertFalse(any(" Z" in s for s in d.commands))

if __name__ == "__main__":
    unittest.main()
