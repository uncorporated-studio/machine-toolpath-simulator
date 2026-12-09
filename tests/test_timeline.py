import json
import csv
import math
import tempfile
import time
import unittest
from pathlib import Path
from unittest.mock import patch

from test_batching import FakeDuet
from timeline_playback import Interval, lookahead_plan, micro_pause_stitches, resampled_indices, scheduled_intervals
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
        self.assertEqual(e.path[0], (110, -250))
        self.assertEqual(e.path[-1], (1110, -1250))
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

    def test_resampling_bounds_timed_error_after_scaling_and_frame_selection(self):
        recording = json.loads(next((ROOT / "inputs").glob("*.timeline.json")).read_text())
        e = self.engine
        e.set_path(recording, e.box, timeline=True, first_frame=242, last_frame=494)
        raw, times = e.path, e.frame_times
        e.set_path(recording, e.box, timeline=True, first_frame=242, last_frame=494, resample_tolerance_mm=.5)
        self.assertLess(len(e.path), len(raw))
        self.assertEqual((e.path[0], e.path[-1]), (raw[0], raw[-1]))
        self.assertEqual(e.source_times, times)
        self.assertEqual(e.preview_timeline(.5)["duration_s"], times[-1] * 2)
        for point, t in zip(raw, times):
            self.assertLessEqual(math.dist(point, interpolate(e.path, e.frame_times, t)), .5)
        self.assertEqual(e.state()["original_path"][0], [round(v, 3) for v in raw[0]])
        self.assertIsNone(e.state(str(e.path_revision))["original_path"])
        revision = e.path_revision
        for invalid in (-1, float("nan"), True):
            with self.assertRaises(ValueError):
                e.set_path(recording, e.box, timeline=True, resample_tolerance_mm=invalid)
        self.assertEqual(e.path_revision, revision)
        e.set_path(recording, e.box, timeline=True, first_frame=242, last_frame=494)
        self.assertEqual(e.path, raw)
        self.assertIsNone(e.state()["original_path"])

    def test_micro_pause_stitch_preserves_both_timestamps(self):
        for mode in ("line", "travel"):
            doc = dict(self.timeline, fields=["y","x","t","mode"],
                       frames=[[10,x,t,mode] for x,t in [(1,0),(2,.1),(2,.15),(2,.25),(4,.3),(5,.4)]])
            for tolerance, lookahead in ((0,False),(.5,False),(.5,True)):
                e = self.engine
                e.set_path(doc, e.box, timeline=True, playback_factor=.5, lookahead=lookahead,
                           resample_tolerance_mm=tolerance)
                self.assertEqual(e.frame_times, [0,.1,.3,.4])
                self.assertEqual(e.path[1:3], [e.original_path[1], e.original_path[4]])
                self.assertEqual(e.source_times, [0,.1,.15,.25,.3,.4])
                self.assertEqual(interpolate(e.original_path, e.source_times, .2), list(e.path[1]))
                self.assertGreater(interpolate(e.path, e.frame_times, .2)[0], e.path[1][0])
        points = [(0,0),(1,0),(1,0),(2,0)]
        for modes in (["idle"]*4,["line","line","pause","line"],["line","line","line","travel"]):
            self.assertEqual(micro_pause_stitches(points,[0,.1,.2,.3],modes), {})
        self.assertEqual(micro_pause_stitches(points,[0,.1,.251,.3],["line"]*4), {})
        for target in ((0,0),(1,1)):
            self.assertEqual(micro_pause_stitches(points[:3]+[target],[0,.1,.2,.3],["line"]*4), {})

    def test_explicit_pause_uses_remaining_camera_time(self):
        # The preceding move has already drained. Use a virtual monotonic clock
        # to check early, late and mixed-mode arrivals without sleeping.
        for mode in ("idle","paused","pause"):
            for arrival, expected_finish in ((1.,3.),(2.5,3.),(4.,4.)):
                doc = dict(self.timeline, fields=["y","x","t","mode"], frames=[
                    [10,0,0,"line"],[10,1,.5,mode],[10,1,1.5,mode],[10,2,2,"line"]])
                e = self.engine
                e.set_path(doc, e.box, timeline=True)
                e.playback_factor = .5
                e.started = 0.
                clock = [arrival]
                def advance(seconds):
                    clock[0] += seconds
                with patch("engine.time.monotonic", side_effect=lambda: clock[0]), patch.object(e.stop_event,"wait",advance):
                    e._wait_for_hold(Interval(1.,3.,10.,""))
                self.assertAlmostEqual(clock[0], expected_finish)
                self.assertEqual(e.machine_time, 3.)
        e.pause_windows = [(.75,1.)]
        clock = [4.]
        with patch("engine.time.monotonic", side_effect=lambda: clock[0]), patch.object(e.stop_event,"wait",advance):
            e._wait_for_hold(Interval(1.,3.,10.,""))
        self.assertAlmostEqual(clock[0], 5.5)

    def test_corner_hold_reversal_and_speed_changes_survive_resampling(self):
        path = [(0,0), (1,0), (2,0), (2,1), (2,1), (2,2), (2,1)]
        self.assertEqual(resampled_indices(path, list(range(7)), 10), [0,2,3,4,5,6])
        # A spatially straight segment still needs a waypoint when its
        # original timestamp implies a materially different speed.
        self.assertEqual(resampled_indices([(0,0),(1,0),(4,0)], [0,.75,1], .5), [0,1,2])

    def test_lookahead_window_boundaries_holds_and_corners(self):
        path = [(0,0),(1,0),(2,0),(3,0),(3,1),(3,1),(3,0)]
        times = [0,.2,1,1.1,1.2,2,2.1]
        planned, retimed = lookahead_plan(path, times, [0,1,2,3,4,4,5], .5, 1.)
        # At 0.5x, two playback seconds cover one second of recording.
        self.assertEqual(planned, [path[i] for i in (0,2,3,4,5,6)])
        self.assertEqual(retimed, [times[i] for i in (0,2,3,4,5,6)])

    def test_lookahead_smooths_feed_on_retained_neighboring_chords(self):
        path = [(0,0),(1,.1),(2,0),(3,.1)]
        times = [0,.1,.8,1.]
        step = math.dist(path[0], path[1])
        lengths = [i * step for i in range(4)]
        planned, retimed = lookahead_plan(path, times, lengths, .01, 2.)
        self.assertEqual(planned, path)
        self.assertEqual((retimed[0], retimed[-1]), (0,1.))
        def spread(clock):
            feeds = [float(m.command.split('F')[1]) for m in
                     scheduled_intervals(path, clock, lengths, 1., 4., 10000)]
            return max(feeds) - min(feeds)
        self.assertGreater(spread(times), 0)
        self.assertAlmostEqual(spread(retimed), 0.)

    def test_lookahead_shares_feed_across_a_stitch_on_either_machine_path(self):
        # The stitched chord and its neighbors take different speeds on the camera.
        # At 0.5x a 40 mm stroke in one playback second should request F2400.
        box = dict(x_min=410, x_max=450, y_min=-700, y_max=-650)
        for with_orbit in (False, True):
            frames = [[10,x,t,"line"] for x,t in [(0,0),(1,.06),(1,.16),(3,.23),(4,.5)]]
            if with_orbit:
                frames.append([10,4,.6,"orbit"])
            doc = dict(self.timeline, fields=["y","x","t","mode"], frames=frames)
            e = self.engine
            e.set_path(doc, box, timeline=True, resample_tolerance_mm=.5, lookahead=True, playback_factor=.5)
            if with_orbit:
                track = e.orbit_sections[0]
                path, clock = track.points, track.times
            else:
                path, clock = e.path, e.frame_times
            self.assertEqual(clock, [0,.125,.375,.5])
            self.assertEqual(e.source_times[:5], [0,.06,.16,.23,.5])
            moves = list(scheduled_intervals(path, clock, [0,10,30,40], .5, 1.2, 10000))
            self.assertEqual({float(m.command.split(" F")[1]) for m in moves}, {2400.})

    def test_lookahead_live_dispatch_and_source_clock(self):
        e = self.engine
        doc = dict(self.timeline, frames=[[10,x,t] for x,t in [(0,0),(1,.01),(3,.18),(10,.2)]])
        box = dict(x_min=410, x_max=415, y_min=-700, y_max=-695)
        loaded = e.set_path(doc, box, timeline=True, resample_tolerance_mm=.5, lookahead=True, playback_factor=.5)
        self.assertEqual((loaded['lookahead_s'], loaded['points']), (2,2))
        self.assertEqual(e.preview_timeline(.5)['gcode_moves'], 1)
        for operation in (lambda: e.start(dict(playback_factor=1)), lambda: e.preview_timeline(1)):
            with self.assertRaisesRegex(ValueError, 'rebuild'):
                operation()
        e.duet = FakeDuet(e.path[0])
        with tempfile.TemporaryDirectory() as folder, patch('engine.ROOT', Path(folder)):
            e.start(dict(mode='live', batching=True))
            for worker in e.workers:
                worker.join(2)
            with e.log_path().open() as log:
                final = list(csv.DictReader(log))[-1]
        self.assertEqual(final['event'], 'reported_endpoint')
        self.assertEqual(float(final['lookahead_s']), 2.)
        self.assertEqual((e.commands_sent, e.samples_generated), (1,4))
        self.assertEqual(e.duet.http_posts[-2], ['G53 G1 X415.00000 Y-697.50000 F750.00000000'])
        e.set_path(doc, box, timeline=True)
        self.assertEqual(e.state()['lookahead_s'], 0.)

    def test_actual_diagonal_count_and_exact_endpoint_distance(self):
        e = self.engine
        recording = json.loads(next((ROOT / 'inputs').glob('*.timeline.json')).read_text())
        for lookahead in (False, True):
            e.set_path(recording, e.box, timeline=True, first_frame=2502, last_frame=2529,
                       resample_tolerance_mm=5 if lookahead else 0, lookahead=lookahead, playback_factor=.5)
            moves = list(scheduled_intervals(e.path, e.frame_times, e.lengths, .5, 1.2, 10000))
            self.assertEqual(e.preview_timeline(.5)['gcode_moves'], len(moves))
            self.assertEqual(moves[-1].distance, e.lengths[-1])
            self.assertTrue(all(x.end - x.start <= 1.2 for x in moves))
            self.assertTrue(all(float(x.command.split('F')[1]) <= 10000 for x in moves))
            if lookahead:
                self.assertLess(len(moves), 27)

    def test_resampled_live_moves_and_csv_use_original_clock(self):
        e = self.engine
        doc = dict(self.timeline, frames=[[10, x, .02*i] for i,x in enumerate([0,1,2,3,3,3])])
        box = dict(x_min=410, x_max=410.3, y_min=-700, y_max=-699)
        e.set_path(doc, box, timeline=True, resample_tolerance_mm=.25)
        e.duet = FakeDuet(e.path[0])
        with tempfile.TemporaryDirectory() as folder, patch("engine.ROOT", Path(folder)):
            e.start({"mode":"live", "playback_factor":.5, "batching":True})
            for worker in e.workers:
                worker.join(2)
            with e.log_path().open() as log:
                rows = list(csv.DictReader(log))
        self.assertFalse(e.playing)
        self.assertEqual(e.error, "")
        self.assertEqual(e.commands_sent, 1)
        self.assertEqual(e.samples_generated, 6)
        self.assertEqual(e._unsent_count(), 0)
        self.assertAlmostEqual(e.latest_t, .2)
        self.assertEqual(rows[-1]["event"], "reported_endpoint")
        self.assertEqual([rows[-1][k] for k in ("resample_tolerance_mm","source_frames","planned_points")],
                         ["0.25","6","4"])

    def test_resize_recorded_extents_independently(self):
        self.timeline["frames"][1][:2] = [15, 30]
        box = dict(x_min=100, x_max=700, y_min=-900, y_max=-700)
        self.engine.set_path(self.timeline, box, timeline=True)
        self.assertEqual(self.engine.path, [(100, -700), (220, -800), (700, -900)])

    def test_constant_axes_are_centered(self):
        for row in self.timeline["frames"]:
            row[0] = 10
        self.load(self.timeline)
        self.assertEqual(self.engine.path[-1], (1110, -750))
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
        self.assertEqual(full["speed_count"], 4507)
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
        e.duet.acceleration.update(X=650, Y=150)
        with tempfile.TemporaryDirectory() as folder, patch("engine.ROOT", Path(folder)):
            e.start({"mode":"live"})
            for worker in e.workers:
                worker.join(2)
        self.assertFalse(e.error)
        self.assertEqual(e.duet.acceleration, {"X":500, "Y":150, "Z":100})
        commands = [cmd for post in e.duet.http_posts for cmd in post]
        self.assertLess(commands.index("M201 X500"), next(i for i,c in enumerate(commands) if c.startswith("G53")))
        self.assertTrue(any(cmd.endswith(" F10000.00000000") for cmd in commands))
        self.assertTrue(e.sim_complete)
        self.assertFalse(e.playing)

    def test_unconfirmed_acceleration_cap_prevents_motion(self):
        e = self.engine
        self.load(self.timeline)
        e.duet = FakeDuet(e.path[0])
        e.duet.acceleration["X"] = 650
        with patch.object(e.duet, "_move"):
            with self.assertRaisesRegex(ValueError, "did not confirm"):
                e.start({"mode":"live"})
        self.assertFalse(e.playing)
        self.assertEqual(e.duet.http_posts, [["G21"], ["G90"], ["M201 X500"]])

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
