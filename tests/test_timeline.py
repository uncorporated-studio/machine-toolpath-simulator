import json
import tempfile
import time
import unittest
from pathlib import Path
from unittest.mock import patch

from test_batching import FakeDuet
from timeline_playback import scheduled_intervals
from engine import Engine, ROOT, interpolate


class TestCameraTimeline(unittest.TestCase):
    def setUp(self):
        self.engine = Engine()
        self.timeline = {
            "fields": ["y", "x", "t"],
            "paper": {"width": 100, "height": 50, "unit": "mm"},
            "frames": [[10, 25, 3], [10, 25, 3.02], [20, 50, 3.04]],
        }

    def load(self, document):
        return self.engine.set_path(document, self.engine.box, timeline=True)

    def test_recording(self):
        recording = ROOT / "inputs/sheet_2026-11-28_13-07-43.timeline.json"
        summary = self.load(json.loads(recording.read_text()))
        self.assertEqual(summary["points"], 19931)
        self.assertEqual(summary["duration_s"], 664.333)

    def test_replay_preserves_stationary_frames_and_timing(self):
        self.load(self.timeline)
        e = self.engine
        self.assertEqual(e.path[0], (410, -550))
        self.assertEqual(e.path[-1], (810, -950))
        self.assertEqual(interpolate(e.path, e.frame_times, 0.01), list(e.path[0]))
        with tempfile.TemporaryDirectory() as folder, patch("engine.ROOT", Path(folder)):
            e.start({})
            e.workers[0].join(1)
            state = e.state()
            self.assertTrue(state["sim_complete"])
            self.assertEqual(state["elapsed_s"], 0.04)
            self.assertEqual(state["sim_position"], list(e.path[-1]))
            self.assertEqual(state["samples_generated"], 3)
            self.assertEqual(state["commands_sent"], 0)

    def test_resize_recorded_extents_independently(self):
        self.timeline["frames"][1][:2] = [15, 30]
        box = dict(x_min=100, x_max=700, y_min=-900, y_max=-700)
        self.engine.set_path(self.timeline, box, timeline=True)
        self.assertEqual(self.engine.path, [(100, -700), (220, -800), (700, -900)])

    def test_constant_axes_are_centered(self):
        for row in self.timeline["frames"]:
            row[0] = 10
        self.load(self.timeline)
        self.assertEqual(self.engine.path[-1], (810, -750))
        for row in self.timeline["frames"]:
            row[1] = 25
        self.load(self.timeline)
        self.assertEqual(self.engine.path, [(610, -750)] * 3)
        self.assertAlmostEqual(self.engine.frame_times[-1], 0.04)

    def test_preview_and_excerpt(self):
        recording = json.loads((ROOT / "inputs/sheet_2026-11-28_13-07-43.timeline.json").read_text())
        self.load(recording)
        e = self.engine
        full = e.preview_timeline(1)
        half = e.preview_timeline(0.5)
        self.assertEqual(full["speed_count"], 46)
        self.assertEqual(half["duration_s"], full["duration_s"] * 2)
        self.assertAlmostEqual(half["peak_speed"], full["peak_speed"] / 2)
        self.assertAlmostEqual(half["peak_accel"], full["peak_accel"] / 4)
        selected = e.path[240:250]
        e.set_path(recording, e.box, timeline=True, first_frame=241, last_frame=250)
        self.assertEqual(e.path, selected)
        for factor in (0, -1, True, float("nan"), 2):
            with self.assertRaises(ValueError):
                e.start({"playback_factor": factor})

    def test_long_move_split_and_stationary_hold(self):
        intervals = list(scheduled_intervals([(0,0),(0,0),(0,0),(2,0)], [0,1,2,4], [0,0,0,2], .5, 1.2, 5400))
        self.assertEqual(intervals[0], (0,4,0,""))
        self.assertEqual(intervals[-1].end, 8)
        self.assertTrue(all(p.end-p.start <= 1.2 for p in intervals[1:]))
        self.assertIn("X2.00000", intervals[-1].command)

    def test_dynamic_feed_ceiling_at_command_generation(self):
        # A 54-by-72 mm diagonal covers 90 mm in one second.
        path = [(0, 0), (54, 72)]
        at_limit = list(scheduled_intervals(path, [0, 1], [0, 90], 1, 1.2, 5400))
        self.assertTrue(at_limit)
        for interval in at_limit:
            self.assertEqual(float(interval.command.split(" F")[1]), 5400)
        capped = list(scheduled_intervals(path, [0, .25], [0, 90], 1, 1.2, 10000))
        self.assertTrue(all(float(p.command.split(" F")[1]) == 10000 for p in capped))
        self.assertEqual(capped[-1].end, .25)
        self.assertEqual(capped[-1].distance, 90)

    def test_live_scaled_clock_and_holds_in_both_batch_modes(self):
        for batching in (False, True):
            with self.subTest(batching=batching):
                e = Engine()
                box = dict(x_min=410, x_max=410.1, y_min=-700, y_max=-699.9)
                doc = dict(self.timeline, frames=[[10,25,0],[10,25,.05],[15,37.5,.10],[20,50,.15],[20,50,.2]])
                e.set_path(doc, box, timeline=True)
                e.duet = FakeDuet(e.path[0])
                with tempfile.TemporaryDirectory() as folder, patch("engine.ROOT", Path(folder)):
                    e.start({"mode":"live", "playback_factor":.5, "batching":batching})
                    time.sleep(.03)
                    self.assertEqual(e.duet.http_posts, [["G21"], ["G90"]])
                    for worker in e.workers:
                        worker.join(2)
                    self.assertFalse(e.playing)
                    self.assertFalse(e.error)
                    self.assertEqual(e.commands_sent, 2)
                    self.assertAlmostEqual(e.latest_t, .4)
                    self.assertAlmostEqual(e.duet.pos["x"], 410.1)
                    moves = [cmd for group in e.duet.http_posts for cmd in group if cmd.startswith("G53")]
                    self.assertAlmostEqual(float(moves[0].split("F")[1]), 42.4264, places=3)
                    self.assertTrue(all("Z" not in cmd for cmd in moves))

    def test_lagged_machine_keeps_sending_when_credit_returns(self):
        e = self.engine
        box = dict(x_min=410, x_max=410.1, y_min=-700, y_max=-699.9)
        doc = dict(self.timeline, frames=[[10, i, i / 10] for i in range(11)])
        e.set_path(doc, box, timeline=True)
        e.duet = FakeDuet(e.path[0])
        with tempfile.TemporaryDirectory() as folder, patch("engine.ROOT", Path(folder)), \
                patch.object(e.duet, "_move"), \
                patch.dict("engine.CONFIG", maximum_queued_ahead_seconds=.25):
            e.start({"mode":"live", "batching":True})
            try:
                with e.lock:
                    e.started -= 20
                time.sleep(.5)
                self.assertGreater(e.estimated_lag, 15)
                self.assertTrue(e.playing)
                self.assertEqual(e.error, "")
                self.assertGreater(e.commands_sent, 0)
                self.assertLessEqual(e.sent_time, .25)
                sent = e.commands_sent
                e.duet.pos["x"] = e.path[sent][0]
                time.sleep(.5)
                self.assertGreater(e.commands_sent, sent)
            finally:
                e.stop()
                for worker in e.workers:
                    worker.join(2)

    def test_overlimit_demand_streams_with_verified_caps(self):
        e = self.engine
        e.set_path(self.timeline, dict(x_min=410, x_max=415, y_min=-700, y_max=-695), timeline=True)
        self.assertGreater(e.preview_timeline(1)["accel_count"], 0)
        e.duet = FakeDuet(e.path[0])
        e.duet.acceleration.update(X=500, Y=150)
        with tempfile.TemporaryDirectory() as folder, patch("engine.ROOT", Path(folder)):
            e.start({"mode":"live"})
            for worker in e.workers:
                worker.join(2)
        self.assertFalse(e.error)
        self.assertEqual(e.duet.acceleration, {"X":300, "Y":150, "Z":100})
        commands = [cmd for post in e.duet.http_posts for cmd in post]
        self.assertLess(commands.index("M201 X300"), next(i for i,c in enumerate(commands) if c.startswith("G53")))
        self.assertTrue(any(cmd.endswith(" F10000.00000000") for cmd in commands))
        self.assertTrue(e.sim_complete)
        self.assertFalse(e.playing)

    def test_unconfirmed_acceleration_cap_prevents_motion(self):
        e = self.engine
        self.load(self.timeline)
        e.duet = FakeDuet(e.path[0])
        e.duet.acceleration["X"] = 500
        with patch.object(e.duet, "_move"):
            with self.assertRaisesRegex(ValueError, "did not confirm"):
                e.start({"mode":"live"})
        self.assertFalse(e.playing)
        self.assertEqual(e.duet.http_posts, [["G21"], ["G90"], ["M201 X300"]])

    def test_format_switch_and_failed_load(self):
        self.load(self.timeline)
        revision = self.engine.path_revision
        self.timeline["frames"][1][-1] = 2
        with self.assertRaisesRegex(ValueError, "timestamp"):
            self.load(self.timeline)
        self.assertEqual(self.engine.path_revision, revision)
        with self.assertRaisesRegex(ValueError, "Connect to DSF first"):
            self.engine.start({"mode": "live"})
        with self.assertRaisesRegex(ValueError, "export is available"):
            self.engine.export_gcode({})
        self.engine.set_path([[0, 0], [1, 1]], self.engine.box)
        self.assertFalse(self.engine.state()["timeline"])
        self.assertIn("G53 G1", self.engine.export_gcode({}))
