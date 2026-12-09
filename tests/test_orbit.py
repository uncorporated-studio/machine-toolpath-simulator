import json
import math
import tempfile
import time
import unittest
from pathlib import Path
from unittest.mock import patch

from engine import Engine, ROOT
from orbit_pattern import ARCS_PER_TURN, Circle
from orbit_playback import Orbit, Track
from test_batching import FakeDuet


class TestOrbit(unittest.TestCase):
    def test_circle_starts_on_rim_and_fits(self):
        for anchor in [(50, 50), (5, 5), (0, 10), (95, 96)]:
            circle = Circle.at(anchor, (0, 100, 0, 100))
            self.assertAlmostEqual(math.dist(anchor, circle.center), 10)
            self.assertTrue(all(10 <= v <= 90 for v in circle.center))
            previous = anchor
            for index in range(32):
                end, command = circle.arc(index)
                self.assertAlmostEqual(math.dist(previous, end), 20 * math.sin(math.pi / 32))
                self.assertTrue(command.startswith("G53 G3 "))
                self.assertTrue(command.endswith(" F2000"))
                previous = end
            self.assertAlmostEqual(math.dist(end, anchor), 0)
        with self.assertRaisesRegex(ValueError, "No room"):
            Circle.at((0, 0), (0, 100, 0, 100))

    def test_reported_arc_progress_wraps_and_ignores_stale_samples(self):
        circle = Circle.at((50, 50), (0, 100, 0, 100))
        previous = ARCS_PER_TURN - 2
        end, _ = circle.arc(ARCS_PER_TURN + 2)
        self.assertAlmostEqual(circle.reported_arc_progress(end, previous, previous+8), ARCS_PER_TURN+3)
        self.assertEqual(circle.reported_arc_progress(end, previous, previous+2), previous)
        self.assertEqual(circle.reported_arc_progress(circle.center, previous, previous+8), previous)
        stale, _ = circle.arc(previous-2)
        self.assertEqual(circle.reported_arc_progress(stale, previous, previous+8), previous)

    def test_orbit_stream_refills_from_feedback_and_waits_only_at_exit(self):
        circle = Circle.at((500,-500), (110,1110,-1250,-250))
        for batching, feedback in ((False, True), (True, True), (True, False)):
            engine = Engine()
            engine.mode = "live"
            engine.batching = batching
            engine.duet = FakeDuet(circle.anchor)
            engine.machine = {"x":500, "y":-500}
            # Virtual clock and firmware. Simulate 50 ms per arc, and poll
            # completed endpoints independently of submission acknowledgements.
            now = [10.]
            engine.started = now[0]
            def tick(wait):
                now[0] += wait
                if feedback:
                    done = min(engine.commands_sent, int((now[0]-engine.started)/.05))
                    xy = circle.arc(done-1)[0] if done else circle.anchor
                    engine.machine.update(x=xy[0], y=xy[1])
                    engine.last_poll_monotonic = now[0]
                    engine.last_poll_ms = 0
                    self.assertLessEqual(engine.commands_sent-done, 12)
            with patch("engine.time.monotonic", side_effect=lambda: now[0]), patch.object(engine.stop_event,"wait",tick):
                end, sent = engine._stream_orbit(Orbit(circle, 0, 3., 3.), 0)
            posts = engine.duet.http_posts
            self.assertEqual(posts[-1], ["M400"])
            self.assertTrue(all(all(code.startswith("G53 G3") for code in post) for post in posts[:-1]))
            self.assertEqual(sent, len(engine.machine_trace))
            self.assertEqual(end, circle.arc(sent-1)[0])
            self.assertEqual(engine.requests_sent, len(posts)-1)
            self.assertEqual(max(map(len, posts)), 3 if batching else 1)
            if feedback:
                self.assertEqual(sent, math.ceil(3. / (circle.arc_length * 60 / 2000)))
            else:
                self.assertEqual(sent, 12)

    def test_recorded_boundaries_and_mid_orbit_anchor(self):
        document = json.loads(next((ROOT / "inputs").glob("*.timeline.json")).read_text())
        engine = Engine()
        engine.set_path(document, engine.box, timeline=True, first_frame=247, last_frame=348,
                        resample_tolerance_mm=5, lookahead=True)
        tracking, orbit, resumed = engine.orbit_sections
        self.assertEqual([type(s) for s in engine.orbit_sections], [Track, Orbit, Track])
        self.assertEqual(orbit.circle.anchor, tracking.points[-1])
        self.assertEqual(resumed.points[0], engine.original_path[312-247])
        self.assertEqual(orbit.end, engine.source_times[312-247])
        engine.set_path(document, engine.box, timeline=True, first_frame=280, last_frame=290)
        self.assertEqual(engine.machine_start, orbit.circle.anchor)
        self.assertNotEqual(engine.machine_start, engine.path[0])

    def example(self, end_mode="line"):
        return {"fields":["t","x","y","mode"], "paper":{"width":100,"height":100,"unit":"mm"},
                "frames":[[0, 0, 50, "line"], [.05, 50, 50, "orbit"],
                          [.06, 100, 50, "orbit"], [.07, 1, 50, end_mode]]}

    def test_short_orbit_resumes_first_target_and_idle_holds_endpoint(self):
        for end_mode in ("line", "idle"):
            engine = Engine()
            box = dict(x_min=410, x_max=510, y_min=-750, y_max=-650)
            engine.set_path(self.example(end_mode), box, timeline=True)
            duet = FakeDuet(engine.machine_start)
            engine.duet = duet
            original_move = duet._move

            def move(code):
                if code.startswith("G53 G3"):
                    original_move(code.replace("G53 G3", "G53 G1"))
                    time.sleep(.04)  # The line signal arrives during the first arc.
                else:
                    original_move(code)

            with tempfile.TemporaryDirectory() as folder, patch("engine.ROOT", Path(folder)), patch.object(duet, "_move", move):
                engine.start(dict(mode="live", batching=True))
                for worker in engine.workers:
                    worker.join(2)
                self.assertFalse(engine.playing)
                self.assertFalse(engine.error)
                self.assertIn("reported_endpoint", engine.log_path().read_text())
            commands = [c for post in duet.http_posts for c in post]
            arcs = [c for c in commands if c.startswith("G53 G3")]
            self.assertEqual(len(arcs), 1)
            i = commands.index(arcs[0])
            self.assertIn("G17", commands[:i])
            self.assertEqual(commands[i+1], "M400")
            if end_mode == "line":
                self.assertTrue(commands[i+2].startswith("G53 G1 X411.00000 Y-700.00000"))
            else:
                self.assertEqual(commands[-1], "M400")
                self.assertNotEqual(engine.machine_endpoint, engine.path[-1])

    def test_simulation_only_animates_camera_and_machine_separately(self):
        engine = Engine()
        engine.set_path(self.example(), engine.box, timeline=True, resample_tolerance_mm=5)
        with tempfile.TemporaryDirectory() as folder, patch("engine.ROOT", Path(folder)):
            engine.start(dict(mode="simulation"))
            for worker in engine.workers:
                worker.join(2)
        state = engine.state()
        self.assertFalse(state["playing"])
        self.assertTrue(state["sim_complete"])
        self.assertEqual(state["frame_index"], 3)
        self.assertEqual(state["commands_sent"], 0)
        trace = state["machine_trace"]
        self.assertEqual(sum(item[0]=="A" for item in trace), 1)
        self.assertEqual(trace[-1][1:], tuple(state["sim_position"]))
        self.assertEqual(engine.state(trace_revision=str(state["trace_revision"]), trace_since=len(trace))["machine_trace"], [])
