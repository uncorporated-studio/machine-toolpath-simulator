"""SVG-time-series simulator, path mapper and bounded DSF command sender.

Live G-code affects XY ONLY, in machine coordinates (G53). Z is read
for display but is deliberately never commanded in this first test.
"""
import bisect
import json
import math
import pathlib
import threading
import time
from collections import deque
import orbit_pattern
from orbit_playback import Orbit, Track, distances, sections, tracking_plan
from telemetry import RunLog
from timeline_playback import micro_pause_stitches, stationary_pause_windows, lookahead_plan, resampled_indices, scheduled_intervals, timing_preview, validate_factor

from duet_client import DuetClient, DuetError, axes_from_model, machine_position
from dsf_stream import CodeStreamClient

ROOT = pathlib.Path(__file__).resolve().parent
CONFIG = json.loads((ROOT / "machine_config.json").read_text())


def require_number(value):
    if not isinstance(value, (int, float)) or isinstance(value, bool) or not math.isfinite(value):
        raise ValueError("Expected a finite number")
    return float(value)


def axes_above_acceleration_cap(model):
    axes = axes_from_model(model)
    above = []
    for letter in ("X", "Y"):
        value = axes.get(letter, {}).get("acceleration")
        if type(value) not in (int, float) or not math.isfinite(value) or value <= 0:
            raise ValueError(f"Cannot verify Duet {letter} acceleration")
        if value > CONFIG["maximum_xy_acceleration_mm_s2"]:
            above.append(letter)
    return above


def drawing_bounds(box):
    a, b = float(box["x_min"]), float(box["x_max"])
    c, d = float(box["y_min"]), float(box["y_max"])
    if a >= b or c >= d:
        raise ValueError("Drawing box minimum must be smaller than maximum")
    limits = CONFIG["hard_limits_mm"]
    margin = 10
    if not (limits["X"][0] + margin <= a < b <= limits["X"][1] - margin
            and limits["Y"][0] + margin <= c < d <= limits["Y"][1] - margin):
        raise ValueError("Drawing box must be at least 10 mm inside the configured XY limits")
    return a, b, c, d


def drawing_transform(width, height, box):
    a, b, c, d = drawing_bounds(box)
    scale = min((b - a) / max(width, 1e-9), (d - c) / max(height, 1e-9))
    xpad = ((b - a) - width * scale) / 2
    ypad = ((d - c) - height * scale) / 2
    # SVG Y increases downward. Machine Y decreases from 0 toward -1500.
    return a + xpad, d - ypad, scale


def map_timeline(document, box):
    if not isinstance(document, dict):
        raise ValueError("Expected a camera timeline object")
    fields = document.get("fields")
    if not isinstance(fields, list) or any(fields.count(key) != 1 for key in ("t", "x", "y")):
        raise ValueError("Timeline fields must include t, x and y once each")
    columns = [fields.index(key) for key in ("t", "x", "y")]
    paper = document.get("paper")
    if not isinstance(paper, dict) or paper.get("unit") != "mm":
        raise ValueError("Expected paper dimensions in mm")
    width, height = (require_number(paper.get(k)) for k in ("width", "height"))
    if min(width, height) <= 0:
        raise ValueError("Paper dimensions must be positive")
    left, right, bottom, top = drawing_bounds(box)
    frames = document.get("frames")
    if not isinstance(frames, list) or not 2 <= len(frames) <= 50000:
        raise ValueError("Timeline must contain 2 to 50,000 frames")
    times, xs, ys = [], [], []
    for index, row in enumerate(frames):
        if not isinstance(row, list) or len(row) != len(fields):
            raise ValueError(f"Frame {index + 1} must match the fields list")
        t, x, y = (require_number(row[col]) for col in columns)
        if t < 0 or (times and t <= times[-1]):
            raise ValueError(f"Frame {index + 1} needs an increasing timestamp in seconds")
        if not (0 <= x <= width and 0 <= y <= height):
            raise ValueError(f"Frame {index + 1} is outside the paper")
        times.append(t)
        xs.append(x)
        ys.append(y)

    def fit_axis(values, start, end):
        low, high = min(values), max(values)
        if low == high:
            return [(start + end) / 2] * len(values)
        return [start + ((v - low) / (high - low)) * (end - start) for v in values]

    path = list(zip(fit_axis(xs, left, right), fit_axis(ys, top, bottom)))
    lengths = [0.]
    for previous, current in zip(path, path[1:]):
        lengths.append(lengths[-1] + math.dist(previous, current))
    return path, lengths, [t - times[0] for t in times]


def map_svg_points(points, box, minimum_spacing):
    if not isinstance(points, list) or len(points) < 2 or len(points) > 50000:
        raise ValueError("SVG must contain between 2 and 50,000 sampled points")
    pts = [(require_number(p[0]), require_number(p[1])) for p in points]
    xmin, xmax = min(p[0] for p in pts), max(p[0] for p in pts)
    ymin, ymax = min(p[1] for p in pts), max(p[1] for p in pts)
    width, height = xmax - xmin, ymax - ymin
    if max(width, height) < 1e-7:
        raise ValueError("SVG path has no measurable size")
    left, top, scale = drawing_transform(width, height, box)
    mapped = [(left + (x - xmin) * scale, top - (y - ymin) * scale) for x, y in pts]
    filtered = [mapped[0]]
    for x, y in mapped[1:-1]:
        if math.hypot(x - filtered[-1][0], y - filtered[-1][1]) >= minimum_spacing:
            filtered.append((x, y))
    if math.dist(filtered[-1], mapped[-1]) > 1e-6:
        filtered.append(mapped[-1])
    if len(filtered) < 2:
        raise ValueError("Path too short after sampling")
    lengths = [0.0]
    for p, q in zip(filtered, filtered[1:]):
        lengths.append(lengths[-1] + math.dist(p, q))
    if lengths[-1] <= 0:
        raise ValueError("Path length must be greater than zero")
    return filtered, lengths


def interpolate(path, lengths, distance):
    distance = max(0., min(float(distance), lengths[-1]))
    i = min(bisect.bisect_right(lengths, distance) - 1, len(path) - 2)
    seg = lengths[i + 1] - lengths[i]
    u = 0 if seg < 1e-10 else (distance - lengths[i]) / seg
    x = path[i][0] + (path[i + 1][0] - path[i][0]) * u
    y = path[i][1] + (path[i + 1][1] - path[i][1]) * u
    return [x, y]


def project_progress(path, lengths, xy, prev_distance, max_distance):
    """Estimate machine progress by nearest point on path (monotonic window).

    In an intersecting/self-overlapping trajectory this is only an estimate.
    """
    lo = max(0, bisect.bisect_left(lengths, max(0, prev_distance - 5)) - 1)
    hi = min(len(path) - 2, bisect.bisect_right(lengths, max_distance + 10))
    best = (float("inf"), prev_distance)
    x, y = xy
    for i in range(lo, hi + 1):
        if i + 1 >= len(path):
            break
        ax, ay = path[i]
        bx, by = path[i + 1]
        dx, dy = bx - ax, by - ay
        d2 = dx * dx + dy * dy
        t = 0 if d2 < 1e-12 else max(0, min(1, ((x - ax) * dx + (y - ay) * dy) / d2))
        error = (x - (ax + dx * t)) ** 2 + (y - (ay + dy * t)) ** 2
        prog = lengths[i] + (lengths[i + 1] - lengths[i]) * t
        if error < best[0]:
            best = (error, prog)
    return max(prev_distance, min(max_distance, best[1]))


def gcode_move(xy, feed):
    """Identical XY move formatting in live streaming and offline export."""
    return f"G53 G1 X{xy[0]:.3f} Y{xy[1]:.3f} F{feed:.0f}"


def playback_packets(path, lengths, sample_hz, sim_speed):
    """Deterministic offline counterpart to the simulator's clocked sampler.

    Same timeline: t=0, 1/rate, ... strictly before path duration,
    followed by the exact endpoint at t=duration.
    """
    duration = lengths[-1] / sim_speed
    index = 0
    period = 1.0 / sample_hz
    while index * period < duration:
        timestamp = index * period
        distance = timestamp * sim_speed
        yield (timestamp, distance, interpolate(path, lengths, distance))
        index += 1
    yield (duration, lengths[-1], list(path[-1]))


class Engine:
    def __init__(self, bridge_mode="mac-http"):
        if bridge_mode not in ("mac-http", "pi-http", "pi-codestream"):
            raise ValueError("PLOTTER_BRIDGE_MODE must be mac-http, pi-http, or pi-codestream")
        self.bridge_mode = bridge_mode
        self.local_dsf_url = "http://127.0.0.1" if bridge_mode != "mac-http" else None
        self.lock = threading.RLock()
        self.duet = None
        self.path = []
        self.frame_times = []
        self.source_times = []
        self.orbit_sections = []
        self.machine_start = self.machine_endpoint = None
        self.active_track = None
        self.machine_trace = []
        self.trace_revision = 0
        self.pause_windows = []
        self.original_lengths = []
        self.original_path = []
        self.resample_tolerance_mm = 0.
        self.lookahead_s = 0.
        self.plan_factor = 1.
        self.first_frame = 1
        self.playback_factor = 1.
        self.sent_time = self.machine_time = 0.
        self.submitted_frame = 0
        self.path_revision = 0
        self.frame_index = 0
        self.lengths = []
        self.box = dict(CONFIG["default_drawing_box_mm"])
        self.positioning = False
        self.playing = False
        self.stop_event = threading.Event()
        self.mode = "simulation"
        self.error = ""
        self.machine = None
        self.machine_state = None
        self.sim_head = None
        self.progress_mm = 0.
        self.sent_progress_mm = 0.
        self.latest_sample_progress_mm = 0.
        self.samples_generated = 0
        self.commands_sent = 0
        self.requests_sent = 0
        self.batching = False  # Default OFF = exact existing single-command sender
        self.last_batch_size = 0
        self.queue = deque()
        self.speed = CONFIG["default_sim_speed_mm_s"]
        self.feed = CONFIG["default_command_feed_mm_min"]
        self.rate = CONFIG["default_sample_hz"]
        self.started = 0.
        self.latest_t = 0.
        self.send_lag = 0.
        self.estimated_lag = 0.
        self.sim_complete = False
        self.last_command = ""
        self.runlog = None
        self.last_log_path = None
        self.last_poll_monotonic = None
        self.last_send_monotonic = None
        self.last_poll_ms = None
        self.last_send_ms = None
        self.last_send_interval_ms = None
        self.max_send_ms = 0.
        self.max_poll_ms = 0.
        self.speed_factor = None
        self.last_status_time = None
        self.workers = []
        self.finished_at = None

    def _unsent_count(self):
        if self.frame_times and self.mode == "live":
            return max(0, self.samples_generated - self.submitted_frame)
        return len(self.queue)

    def _log(self, event, event_ms=None, interval_ms=None, note='', current_move=None):
        # State snapshot under the shared lock; model coords are *reported*, not encoder readings.
        with self.lock:
            if self.runlog is None:
                return
            m = self.machine or {}
            row = dict(event=event,
                elapsed_s=round(time.monotonic() - self.started, 4),
                event_ms=round(event_ms, 3) if event_ms is not None else '',
                interval_ms=round(interval_ms, 3) if interval_ms is not None else '',
                sim_elapsed_s=round(self.latest_t, 4),
                machine_lag_s=round(self.estimated_lag, 4),
                submitted_ahead_s=round(self.send_lag, 4),
                unsent_samples=self._unsent_count(),
                samples_generated=self.samples_generated,
                commands_submitted=self.commands_sent,
                http_requests=0 if self.bridge_mode == "pi-codestream" else self.requests_sent,
                movement_submissions=self.requests_sent,
                resample_tolerance_mm=self.resample_tolerance_mm if self.frame_times else "",
                lookahead_s=self.lookahead_s if self.frame_times else "",
                first_frame=self.first_frame if self.frame_times else "",
                source_frames=len(self.source_times) if self.frame_times else "",
                planned_points=len(self.path) if self.frame_times else "",
                bridge_mode=self.bridge_mode,
                batching_enabled=int(self.batching),
                last_batch_size=self.last_batch_size,
                sim_progress_mm=round(self.latest_sample_progress_mm if self.frame_times else self.latest_t * self.speed, 3),
                submitted_progress_mm=round(self.sent_progress_mm, 3),
                machine_progress_mm=round(self.progress_mm, 3),
                machine_x=m.get('x'), machine_y=m.get('y'), machine_z=m.get('z'),
                machine_status=self.machine_state,
                speed_factor=self.speed_factor,
                requested_speed_mm_s=(current_move or {}).get("requestedSpeed"),
                top_speed_mm_s=(current_move or {}).get("topSpeed"),
                sample_hz="" if self.frame_times else self.rate, sim_speed_mm_s="" if self.frame_times else self.speed,
                feed_mm_min="" if self.frame_times else self.feed, note=note, playback_factor=self.playback_factor if self.frame_times else "",
                source_time_s=self.latest_t*self.playback_factor if self.frame_times else "")
            self.runlog.add(row)

    def log_path(self):
        with self.lock:
            return self.last_log_path

    def set_path(self, coords, box, *, timeline=False, first_frame=1, last_frame=None,
                 resample_tolerance_mm=0, lookahead=False, playback_factor=1.):
        with self.lock:
            if self.playing or any(worker.is_alive() for worker in self.workers):
                raise ValueError("Wait for playback to stop before loading a new input")
            orbit_sections = []
            machine_start = None
            original_lengths = []
            original_path = []
            source_times = []
            modes = []
            pause_windows = []
            if type(lookahead) is not bool:
                raise ValueError("Lookahead must be on or off")
            lookahead_s = CONFIG["timeline_lookahead_seconds"] if lookahead else 0.
            if lookahead:
                validate_factor(playback_factor)
                if not timeline:
                    raise ValueError("Lookahead requires a camera timeline")
            if timeline:
                tolerance = require_number(resample_tolerance_mm)
                if tolerance < 0:
                    raise ValueError("Resampling tolerance must be nonnegative")
                if lookahead and not tolerance:
                    raise ValueError("Set a positive path resampling tolerance for lookahead")
                path, lengths, times = map_timeline(coords, box)
                last = len(path) if last_frame is None else last_frame
                if type(first_frame) is not int or type(last) is not int or not 1 <= first_frame < last <= len(path):
                    raise ValueError(f"Choose at least two frames between 1 and {len(path)}")
                selection = slice(first_frame - 1, last)
                fields = coords["fields"]
                if "mode" in fields:
                    col = fields.index("mode")
                    modes = [row[col] for row in coords["frames"]]
                    if "orbit" in modes[selection]:
                        anchor = first_frame - 1
                        while anchor > 0 and modes[anchor] == "orbit":
                            anchor -= 1
                        machine_start = path[anchor]
                        if not 0 < orbit_pattern.FEED_MM_MIN <= CONFIG["maximum_test_feed_mm_min"]:
                            raise ValueError("Orbit feed exceeds the configured range")
                path = path[selection]
                times = [t - times[first_frame-1] for t in times[selection]]
                lengths = [d - lengths[first_frame-1] for d in lengths[selection]]
                source_times = times
                modes = modes[selection]
                stitches = micro_pause_stitches(path, times, modes) if modes else {}
                pause_windows = stationary_pause_windows(path, times, modes)
                if machine_start is not None:
                    original_path, original_lengths = path, lengths
                    orbit_sections = sections(path, times, modes, machine_start, drawing_bounds(box),
                                              tolerance, lookahead_s * playback_factor, stitches)
                if stitches and not orbit_sections:
                    original_path, original_lengths = path, lengths
                    path, times = tracking_plan(path, times, stitches, 0, len(path), tolerance,
                                                lookahead_s * playback_factor)
                    lengths = distances(path)
                elif tolerance:
                    original_path = path
                    if lookahead:
                        original_lengths = lengths
                        path, times = lookahead_plan(path, times, lengths, tolerance, lookahead_s * playback_factor)
                    else:
                        indices = resampled_indices(path, times, tolerance)
                        path = [path[i] for i in indices]
                        times = [times[i] for i in indices]
                    lengths = [0.]
                    for a, b in zip(path, path[1:]):
                        lengths.append(lengths[-1] + math.dist(a, b))
            else:
                tolerance = 0.
                path, lengths = map_svg_points(coords, box, CONFIG["minimum_path_point_spacing_mm"])
                times = []
            self.mode = "simulation"
            self.orbit_sections = orbit_sections
            self.machine_start = machine_start or path[0]
            self.machine_endpoint = path[-1]
            self.active_track = None
            self.machine_trace = []
            self.trace_revision += 1
            self.pause_windows = pause_windows
            self.original_lengths = original_lengths
            self.frame_times = times
            self.original_path, self.source_times = original_path, source_times
            self.first_frame, self.resample_tolerance_mm = first_frame, tolerance
            self.lookahead_s, self.plan_factor = lookahead_s, playback_factor if lookahead else 1.
            self.path_revision += 1
            self.frame_index = 0
            self.latest_t = 0.
            self.sim_complete = False
            self.path, self.lengths, self.box = path, lengths, dict(box)
            self.sim_head = list(path[0])
            self.error = ""
            return {"points": len(path), "source_frames": len(source_times), "lookahead_s": lookahead_s,
                    "duration_s": times[-1] if timeline else None, "length_mm": round(lengths[-1], 1),
                    "start": [round(v, 2) for v in self.machine_start]}

    def connect(self, url, password):
        with self.lock:
            if self.playing or any(t.is_alive() for t in self.workers):
                raise ValueError("Cannot change connection during playback")
        transport = CodeStreamClient if self.bridge_mode == "pi-codestream" else DuetClient
        client = transport(self.local_dsf_url or url, password)
        model = client.connect()
        with self.lock:
            if self.playing or any(t.is_alive() for t in self.workers):
                client.close()
                raise ValueError("Cannot change connection during playback")
            if self.duet is not None:
                self.duet.close()
            self.duet = client
            self.machine_state = model.get("state", {}).get("status")
            self.machine = machine_position(model)
        return {"status": self.machine_state, "axes": self.machine,
                "limits": {k: [a.get("min"), a.get("max")] for k, a in axes_from_model(model).items() if k in ("X", "Y", "Z")}}

    def _check_ready(self, *, move_to_start=False, model=None):
        if self.duet is None:
            raise ValueError("Connect to DSF first")
        if model is None:
            model = self.duet.model()
        status = model.get("state", {}).get("status", "unknown")
        if status != "idle":
            raise ValueError(f"Machine must be idle (currently: {status})")
        axes = axes_from_model(model)
        tracks = [section.points for section in self.orbit_sections if isinstance(section, Track)] if self.orbit_sections else [self.path]
        for axis_name in ("X", "Y", "Z"):
            axis = axes.get(axis_name)
            if not axis or not axis.get("homed", False):
                raise ValueError(f"Machine axis {axis_name} must be homed")
            declared = CONFIG["hard_limits_mm"][axis_name]
            actual_min, actual_max = axis.get("min"), axis.get("max")
            if not all(isinstance(v, (float, int)) and math.isfinite(v) for v in (actual_min, actual_max)):
                raise ValueError(f"Cannot read actual machine limits for {axis_name}")
            # Never move beyond both user config.g and live Object Model constraints.
            if axis_name in ("X", "Y"):
                low, high = max(declared[0], actual_min) + 1, min(declared[1], actual_max) - 1
                index = 0 if axis_name == "X" else 1
                if any(not low <= p[index] <= high for points in tracks for p in points):
                    raise ValueError(f"Path exceeds {axis_name} live machine limits")
        if self.orbit_sections:
            for section in self.orbit_sections:
                if isinstance(section, Orbit):
                    for axis, center in zip(("X", "Y"), section.circle.center):
                        if not (axes[axis]["min"] + 1 <= center - orbit_pattern.RADIUS_MM
                                and center + orbit_pattern.RADIUS_MM <= axes[axis]["max"] - 1):
                            raise ValueError(f"Orbit exceeds {axis} live machine limits")
            for axis, value in zip(("X", "Y"), self.machine_start):
                if not axes[axis]["min"] + 1 <= value <= axes[axis]["max"] - 1:
                    raise ValueError(f"Orbit start exceeds {axis} live machine limits")
        pos = machine_position(model)
        if not all(isinstance(v, (float, int)) and math.isfinite(v) for v in pos.values()):
            raise ValueError("Cannot determine current XYZ machine position")
        err = math.hypot(pos["x"] - self.machine_start[0], pos["y"] - self.machine_start[1])
        max_err = CONFIG["positioning_tolerance_mm" if self.orbit_sections else "maximum_initial_position_error_mm"]
        if not move_to_start and err > max_err:
            raise ValueError(f"Move manually to path start X{self.machine_start[0]:.2f} Y{self.machine_start[1]:.2f} first (distance {err:.1f} mm; max {max_err} mm). Keep the tool lifted.")
        return model

    def export_gcode(self, data):
        """Create the exact sampled XY movements; no Duet connection or Z move.

        This exports the full planned trajectory, not network timing, buffering,
        pauses, or an aborted live run. The operator must position the head at
        the reported start point and choose a safe Z before running the file.
        """
        rate = float(data.get("sample_hz", self.rate))
        speed = float(data.get("sim_speed", self.speed))
        feed = float(data.get("feed_mm_min", self.feed))
        if not (math.isfinite(rate) and math.isfinite(speed) and math.isfinite(feed)
                and 1 <= rate <= 40 and 1 <= speed <= 100
                and 60 <= feed <= CONFIG["maximum_test_feed_mm_min"]):
            raise ValueError("Export parameters outside permitted sample, speed or feed range")
        with self.lock:
            if self.playing or any(t.is_alive() for t in self.workers):
                raise ValueError("Stop playback and wait for workers to finish before exporting")
            if len(self.path) < 2:
                raise ValueError("Load an SVG before exporting G-code")
            if self.frame_times:
                raise ValueError("G-code export is available for SVG paths")
            path = list(self.path)
            lengths = list(self.lengths)
        count = math.ceil(lengths[-1] * rate / speed) + 1
        if count > 50000:
            raise ValueError("Export would exceed 50,000 movements. Reduce the sample rate")
        start = path[0]
        lines = [
            "; Duet Live Path Simulator v1.4 - OFFLINE BENCHMARK ONLY",
            "; Full path sampled identically to live simulator at specified rate/speed.",
            "; IMPORTANT: This file moves XY in machine coordinates (G53).",
            "; No homing, tool selection, travel-to-start, Z moves or tool lifts.",
            "; Operator MUST home the machine, select the tool, verify Z clearance",
            f"; and MANUALLY position to X{start[0]:.3f} Y{start[1]:.3f} before running.",
            "; If started elsewhere, FIRST G1 would move toward the start!",
            "; Ensure Duet speed override is the same as the live comparison.",
            f"; Sample rate: {rate:g} Hz | Sim speed: {speed:g} mm/s | Feed: F{feed:.0f}",
            f"; Path length: {lengths[-1]:.3f} mm | Expected points: {count}",
            "G21", "G90",
        ]
        lines.extend(gcode_move(xy, feed) for _, _, xy in playback_packets(path, lengths, rate, speed))
        return "\n".join(lines) + "\n"

    def _check_plan_factor(self, factor):
        validate_factor(factor)
        if self.lookahead_s and factor != self.plan_factor:
            raise ValueError("Click Load / Rescale Path to rebuild the lookahead plan at this playback speed")

    def preview_timeline(self, factor):
        with self.lock:
            if not self.frame_times:
                raise ValueError("Load a camera timeline first")
            self._check_plan_factor(factor)
            return timing_preview(self.path, self.frame_times, factor, CONFIG["maximum_test_feed_mm_min"],
                                  CONFIG["maximum_xy_acceleration_mm_s2"], CONFIG["maximum_queued_ahead_seconds"])

    def start(self, data):
        mode = str(data.get("mode", "simulation"))
        rate = float(data.get("sample_hz", self.rate))
        speed = float(data.get("sim_speed", self.speed))
        feed = float(data.get("feed_mm_min", self.feed))
        move_to_start = data.get("move_to_start", False)
        if type(move_to_start) is not bool:
            raise ValueError("move_to_start must be true or false")
        batching = data.get("batching", False)
        if not isinstance(batching, bool):
            raise ValueError("Batching must be on or off")
        if mode not in ("simulation", "live"):
            raise ValueError("Invalid mode")
        if not 1 <= rate <= 40 or not 1 <= speed <= 100 or not 60 <= feed <= CONFIG["maximum_test_feed_mm_min"]:
            raise ValueError(f"Sample rate 1–40 Hz, simulation speed 1–100 mm/s, machine feed 60–{CONFIG['maximum_test_feed_mm_min']:g} mm/min")
        with self.lock:
            if self.playing:
                raise ValueError("Already playing")
            if any(t.is_alive() for t in self.workers):
                raise ValueError("Previous worker threads are still stopping. Restart app if this persists.")
            if len(self.path) < 2:
                raise ValueError("Load an SVG or camera timeline first")
            if data.get("path_revision", self.path_revision) != self.path_revision:
                raise ValueError("Loaded path changed. Review the current path before playing")
            factor = data.get("playback_factor", self.plan_factor)
            if self.frame_times:
                self._check_plan_factor(factor)
            approach_distance = 0.
            if mode == "live":
                if move_to_start and "path_revision" not in data:
                    raise ValueError("Review the loaded start position before live playback")
                model = self._check_ready(move_to_start=move_to_start)
                self.machine = machine_position(model)
                if move_to_start:
                    approach_distance = math.dist((self.machine["x"], self.machine["y"]), self.machine_start)
                    if not 0 < CONFIG["positioning_feed_mm_min"] <= CONFIG["maximum_test_feed_mm_min"]:
                        raise ValueError("Positioning feed exceeds the configured range")
                if self.frame_times and model.get("move", {}).get("speedFactor") != 1:
                    raise ValueError("Set Duet speed override to 100% for timed JSON playback")
                # Mode is changed only when a physical run is explicitly selected.
                # G53 on EVERY move avoids tool and workplace offsets.
                self.duet.code("G21", asynchronous=False)
                self.duet.code("G90", asynchronous=False)
                if self.orbit_sections:
                    self.duet.code("G17", asynchronous=False)
                above = axes_above_acceleration_cap(model)
                if above:
                    cap = CONFIG["maximum_xy_acceleration_mm_s2"]
                    self.duet.code("M201 " + " ".join(f"{axis}{cap:g}" for axis in above), asynchronous=False)
                    if axes_above_acceleration_cap(self.duet.model()):
                        raise ValueError("Duet did not confirm the XY acceleration cap")
            self.stop_event = threading.Event()
            self.mode, self.speed, self.feed, self.rate = mode, speed, feed, rate
            self.active_track = None
            self.machine_trace = [("M", *self.machine_start)] if self.original_lengths else []
            self.trace_revision += 1
            self.playback_factor = factor if self.frame_times else 1.
            self.sent_time = self.machine_time = 0.
            self.submitted_frame = 0
            self.batching = batching
            self.queue.clear()
            self.error = ""
            self.playing = True
            self.sim_complete = False
            # Each run needs a fresh completion deadline. Otherwise the status
            # poller can immediately time out based on the previous run.
            self.finished_at = None
            self.sim_head = list(self.path[0])
            self.progress_mm = self.sent_progress_mm = self.latest_sample_progress_mm = 0.
            self.samples_generated = self.commands_sent = self.requests_sent = 0
            self.last_batch_size = 0
            self.send_lag = self.estimated_lag = self.latest_t = 0.
            self.last_command = ""
            if self.runlog:
                self.runlog.close()
            self.runlog = RunLog(ROOT / "diagnostics")
            self.last_log_path = self.runlog.path
            self.last_poll_monotonic = self.last_send_monotonic = None
            self.last_poll_ms = self.last_send_ms = self.last_send_interval_ms = None
            self.max_send_ms = self.max_poll_ms = 0.
            self.speed_factor = None
            self.last_status_time = None
            self.started = time.monotonic()
            self.frame_index = 0
            self.positioning = approach_distance > CONFIG["positioning_tolerance_mm"]
            if self.positioning:
                worker = threading.Thread(target=self._position_then_play, args=(approach_distance,), daemon=True)
                self.workers = [worker]
                worker.start()
            else:
                self._begin_playback()
        return {"running": True, "mode": mode}

    def _begin_playback(self, approach_seconds=0.):
        # Called under the engine lock, including the handoff from positioning.
        self.positioning = False
        self.started = time.monotonic()
        note = f"Camera timeline at {self.playback_factor:g}x" if self.frame_times else f"XY playback; batching={self.batching}"
        if self.lookahead_s:
            note += "; shared feedrate"
        if self.orbit_sections:
            note += f"; orbit {orbit_pattern.ARCS_PER_TURN} arcs/turn at F{orbit_pattern.FEED_MM_MIN:g}"
        if approach_seconds:
            note += f"; positioned at start in {approach_seconds:.2f}s before playback"
        self._log("start", note=note)
        simulate = self._run_timeline if self.frame_times else self._run_simulator
        self.workers = [threading.Thread(target=simulate, daemon=True)]
        if self.mode == "live":
            sender = self._send_timeline if self.frame_times else self._send_loop
            self.workers += [threading.Thread(target=self._poll_status, daemon=True),
                             threading.Thread(target=sender, daemon=True)]
        elif self.original_lengths:
            self.workers.append(threading.Thread(target=self._send_timeline, daemon=True))
        for worker in self.workers:
            worker.start()

    def _position_then_play(self, distance):
        feed = CONFIG["positioning_feed_mm_min"]
        deadline = self.started + 30 + 2 * distance * 60 / feed
        try:
            with self.lock:
                if self.stop_event.is_set():
                    return
                self.last_command = gcode_move(self.machine_start, feed)
                self.duet.code(self.last_command, asynchronous=True)
            while not self.stop_event.is_set():
                model = self.duet.model()
                pos = machine_position(model)
                status = model.get("state", {}).get("status")
                with self.lock:
                    if self.stop_event.is_set():
                        return
                    self.machine, self.machine_state = pos, status
                    if status not in ("idle", "busy"):
                        raise RuntimeError(f"Positioning stopped: Duet status {status}")
                    if not all(isinstance(v, (int, float)) and math.isfinite(v) for v in pos.values()):
                        raise RuntimeError("Lost machine position during approach")
                    if axes_above_acceleration_cap(model):
                        raise RuntimeError("XY acceleration exceeds the live cap")
                    axes = axes_from_model(model)
                    if not all(axes.get(a, {}).get("homed") for a in ("X", "Y", "Z")):
                        raise RuntimeError("Lost homing during approach")
                    if self.frame_times and model.get("move", {}).get("speedFactor") != 1:
                        raise RuntimeError("Duet speed override changed during positioning")
                    if time.monotonic() >= deadline:
                        raise RuntimeError("Timed out waiting for Duet to reach the path start")
                    if status == "idle" and math.dist((pos["x"], pos["y"]), self.machine_start) <= CONFIG["positioning_tolerance_mm"]:
                        self._check_ready(model=model)
                        self._begin_playback(time.monotonic() - self.started)
                        return
                self.stop_event.wait(.15)
        except Exception as exc:
            with self.lock:
                if not self.stop_event.is_set():
                    self._fail(exc)

    def stop(self):
        # STOP SENDING is NOT a hardware emergency stop. Already queued RRF
        # motions can continue; use physical E-stop in an unsafe situation.
        with self.lock:
            self._log('stop', note='Manual stop sending; firmware may continue queued moves')
            if self.runlog:
                self.runlog.close()
            self.stop_event.set()
            self.positioning = False
            self.playing = False
            self.queue.clear()
        return {"stopped_sending": True, "warning": "Queued Duet moves may still execute. Use hardware E-stop if unsafe."}

    def _fail(self, message):
        with self.lock:
            self._log('error', note=str(message))
            if self.runlog:
                self.runlog.close()
            self.error = str(message)
            self.stop_event.set()
            self.positioning = False
            self.playing = False
            self.queue.clear()

    def _run_timeline(self):
        path, times, lengths = ((self.original_path, self.source_times, self.original_lengths)
                                if self.original_lengths else (self.path, self.frame_times, self.lengths))
        while True:
            with self.lock:
                if self.stop_event.is_set():
                    return
                elapsed = min((time.monotonic() - self.started) * self.playback_factor, times[-1])
                self.latest_t = elapsed / self.playback_factor
                index = bisect.bisect_right(times, elapsed) - 1
                self.frame_index = index
                self.samples_generated = bisect.bisect_right(self.source_times, elapsed)
                self.sim_head = interpolate(path, times, elapsed)
                self.latest_sample_progress_mm = lengths[index] + math.dist(path[index], self.sim_head)
                if index == len(times) - 1:
                    self.sim_complete = True
                    self._log("simulation_end", note="Camera timeline complete")
                    if self.mode == "simulation" and not self.original_lengths:
                        self.playing = False
                        self.runlog.close()
                    return
            self.stop_event.wait(min(0.02, (times[index + 1] - elapsed) / self.playback_factor))

    def _run_simulator(self):
        idx = 0
        period = 1. / self.rate
        duration = self.lengths[-1] / self.speed
        try:
            while not self.stop_event.is_set():
                elapsed = max(0., time.monotonic() - self.started)
                with self.lock:
                    self.latest_t = min(duration, elapsed)
                    self.sim_head = interpolate(self.path, self.lengths, min(self.lengths[-1], elapsed * self.speed))
                while idx * period <= elapsed + 1e-6 and idx * period < duration:
                    timestamp = idx * period
                    distance = min(self.lengths[-1], timestamp * self.speed)
                    xy = interpolate(self.path, self.lengths, distance)
                    with self.lock:
                        self.samples_generated += 1
                        self.latest_sample_progress_mm = distance
                        if self.mode == "live":
                            self.queue.append((timestamp, distance, xy))
                    idx += 1
                if elapsed >= duration:
                    with self.lock:
                        self.sim_head = list(self.path[-1])
                        self.sim_complete = True
                        if self.mode == "live":
                            self.queue.append((duration, self.lengths[-1], list(self.path[-1])))
                        else:
                            self.playing = False
                        self._log('simulation_end', note='Simulation time complete, not proof motors are idle')
                        if self.mode != 'live' and self.runlog:
                            self.runlog.close()
                    return
                time.sleep(0.008)
        except Exception as exc:
            self._fail(exc)

    def _wait_for_hold(self, interval):
        # One stationary XY may span several labels. Only its explicit pause
        # portions expire on the camera clock. Other holds keep their duration.
        factor = self.playback_factor
        cursor = interval.start
        index = max(0, bisect.bisect_right(self.pause_windows, (cursor * factor, math.inf)) - 1)
        while cursor < interval.end and not self.stop_event.is_set():
            end = interval.end
            camera_pause = False
            if index < len(self.pause_windows):
                begin, finish = (t / factor for t in self.pause_windows[index])
                if finish <= cursor:
                    index += 1
                    continue
                camera_pause = begin <= cursor
                end = min(end, finish if camera_pause else begin)
            now = time.monotonic()
            deadline = self.started + end if camera_pause else now + (end - cursor)
            while not self.stop_event.is_set():
                remaining = max(0., deadline - time.monotonic())
                with self.lock:
                    self.machine_time = self.sent_time = max(cursor, end - remaining)
                    self.progress_mm = interval.distance
                    self.submitted_frame = bisect.bisect_right(self.source_times, self.sent_time * factor)
                if not remaining:
                    break
                self.stop_event.wait(min(.05, remaining))
            cursor = end

    def _dispatch_track(self, points, times, lengths):
        if len(points) < 2:
            return
        stop = self.stop_event
        lead = CONFIG["maximum_queued_ahead_seconds"]
        intervals = scheduled_intervals(points, times, lengths, self.playback_factor, lead,
                                        CONFIG["maximum_test_feed_mm_min"])
        with self.lock:
            self.active_track = (points, lengths, times)
        if self.mode == "simulation":
            for item in intervals:
                if stop.wait(max(0., self.started + item.end - time.monotonic())):
                    return
                if item.command:
                    with self.lock:
                        self.machine_trace.append(("L", *interpolate(points, lengths, item.distance)))
            return
        moving = False
        interval = next(intervals, None)
        while interval and not stop.is_set():
            if stop.wait(max(0., self.started + interval.start - time.monotonic())):
                return
            if not interval.command:
                # A delayed move must finish before its recorded hold starts.
                if moving:
                    self.duet.code("M400", asynchronous=False)
                    moving = False
                self._wait_for_hold(interval)
                interval = next(intervals, None)
                continue

            batch = []
            with self.lock:
                credit_end = self.machine_time + lead
                distance_end = self.progress_mm + CONFIG["maximum_test_feed_mm_min"] * lead / 60
            send_before = interval.start + CONFIG["batch_max_wait_ms"] / 1000
            limit = CONFIG["batch_max_moves"] if self.batching else 1
            while (interval and interval.command and len(batch) < limit
                   and interval.end <= credit_end + 1e-8 and interval.distance <= distance_end + 1e-8
                   and interval.start <= send_before):
                batch.append(interval)
                interval = next(intervals, None)
            if not batch:
                stop.wait(.01)
                continue
            codes = [item.command for item in batch]
            before = time.monotonic()
            if stop.is_set():
                return
            if self.batching:
                self.duet.code_batch(codes)
            else:
                self.duet.code(codes[0])
            moving = True
            after = time.monotonic()
            with self.lock:
                if stop.is_set():
                    return
                if self.original_lengths:
                    self.machine_trace.extend(("L", *interpolate(points, lengths, item.distance)) for item in batch)
                self.sent_time = batch[-1].end
                self.sent_progress_mm = batch[-1].distance
                self.submitted_frame = bisect.bisect_right(self.source_times, self.sent_time * self.playback_factor)
                self.commands_sent += len(batch)
                self.requests_sent += 1
                self.last_command = codes[-1]
                self.last_batch_size = len(batch)
                self.last_send_ms = (after - before) * 1000
                self.max_send_ms = max(self.max_send_ms, self.last_send_ms)
                if self.last_send_monotonic is not None:
                    self.last_send_interval_ms = (after - self.last_send_monotonic) * 1000
                self.last_send_monotonic = after
                self._log("batch" if self.batching else "command", self.last_send_ms, self.last_send_interval_ms)
        if moving and not stop.is_set():
            self.duet.code("M400", asynchronous=False)

    def _stream_orbit(self, section, first_index):
        circle = section.circle
        live = self.mode == "live"
        period = circle.arc_length * 60 / orbit_pattern.FEED_MM_MIN
        entered = time.monotonic()
        deadline = self.started + section.end / self.playback_factor
        total = max(1, math.ceil((deadline - entered) / period))
        # Allow several status polls per turn, without queuing a full pattern.
        # Less than half a turn makes progress unambiguous even at wraparound.
        capacity = max(1, min(12, (orbit_pattern.ARCS_PER_TURN - 1) // 2,
                              int(CONFIG["maximum_queued_ahead_seconds"] / period)))
        batch_limit = CONFIG["batch_max_moves"] if live and self.batching else 1
        base_distance = self.sent_progress_mm
        submitted = 0
        completed = float(first_index)
        endpoint = circle.anchor
        while submitted < total and not self.stop_event.is_set():
            now = time.monotonic()
            if submitted and now >= deadline:
                break
            count = 1
            if live:
                with self.lock:
                    if (self.last_poll_monotonic is not None and self.last_poll_ms is not None
                            and self.last_poll_monotonic - self.last_poll_ms / 1000 >= entered):
                        xy = (self.machine["x"], self.machine["y"])
                        completed = circle.reported_arc_progress(xy, completed, first_index + submitted)
                        travelled = completed - first_index
                        self.progress_mm = base_distance + travelled * circle.arc_length
                        self.machine_time = min(self.sent_time, entered - self.started + travelled * period)
                outstanding = first_index + submitted - completed
                # Budget the already accepted arcs against both lead and time
                # remaining before the recorded line signal.
                slots = math.floor(capacity - outstanding + 1e-8)
                until_signal = max(1, math.ceil((deadline - now) / period)) - math.floor(outstanding)
                count = min(batch_limit, slots, until_signal, total - submitted)
                if count <= 0:
                    self.stop_event.wait(min(.02, max(0., deadline - now)))
                    continue
            arcs = [circle.arc(first_index + submitted + i) for i in range(count)]
            codes = [code for _, code in arcs]
            if self.stop_event.is_set():
                return endpoint, first_index + submitted
            if live:
                if count > 1:
                    self.duet.code_batch(codes, asynchronous=False)
                else:
                    self.duet.code(codes[0], asynchronous=False)
            submitted += count
            endpoint = arcs[-1][0]
            with self.lock:
                self.machine_trace.extend(("A", *xy, orbit_pattern.RADIUS_MM) for xy, _ in arcs)
                if live:
                    self.commands_sent += count
                    self.requests_sent += 1
                    self.last_batch_size = count
                    self.last_command = codes[-1]
                    self.sent_progress_mm = base_distance + submitted * circle.arc_length
                    self.sent_time = min(section.end / self.playback_factor, entered - self.started + submitted * period)
                    self.submitted_frame = bisect.bisect_right(self.source_times, self.sent_time * self.playback_factor)
                    self.last_send_ms = (time.monotonic() - now) * 1000
                    self.max_send_ms = max(self.max_send_ms, self.last_send_ms)
                    self._log("orbit_arc", event_ms=self.last_send_ms, note=" / ".join(codes))
            if not live:
                self.stop_event.wait(max(0., entered + submitted * period - time.monotonic()))
        if live and submitted and not self.stop_event.is_set():
            self.duet.code("M400", asynchronous=False)
            with self.lock:
                self.progress_mm = self.sent_progress_mm
                self.machine_time = self.sent_time
        return endpoint, first_index + submitted

    def _play_orbits(self):
        """One sender owns XY. Camera playback continues independently during each M400."""
        stop = self.stop_event
        factor = self.playback_factor
        endpoint = self.machine_start
        arc_index = 0
        for section in self.orbit_sections:
            if stop.is_set():
                return
            if isinstance(section, Track):
                points, times = section.points, section.times
                if endpoint != points[0]:
                    points = [endpoint, *points]
                    times = [section.previous_time, *times]
                lengths = distances(points, self.sent_progress_mm)
                self._dispatch_track(points, times, lengths)
                endpoint = points[-1]
                arc_index = 0
                continue
            if stop.wait(max(0., self.started + section.start/factor - time.monotonic())):
                return
            with self.lock:
                self.active_track = None
                self.progress_mm = self.sent_progress_mm
            endpoint, arc_index = self._stream_orbit(section, arc_index)
            while not stop.is_set():
                elapsed = time.monotonic() - self.started
                with self.lock:
                    self.machine_time = self.sent_time = min(section.hold_until / factor, elapsed)
                    self.submitted_frame = bisect.bisect_right(self.source_times, self.sent_time * factor)
                if elapsed >= section.hold_until / factor:
                    break
                stop.wait(min(.05, section.hold_until / factor - elapsed))
        self.machine_endpoint = endpoint

    def _send_timeline(self):
        stop = self.stop_event
        try:
            if self.orbit_sections:
                self._play_orbits()
            else:
                self._dispatch_track(self.path, self.frame_times, self.lengths)
            if stop.wait(max(0., self.started + self.frame_times[-1] / self.playback_factor - time.monotonic())):
                return
            if self.mode == "simulation":
                self.workers[0].join()
            with self.lock:
                if stop.is_set():
                    return
                self.machine_time = self.sent_time = self.frame_times[-1] / self.playback_factor
                self.submitted_frame = len(self.source_times)
                self.progress_mm = self.sent_progress_mm
                self.finished_at = time.monotonic()
                if self.mode == "simulation":
                    self.playing = False
                    self.runlog.close()
                else:
                    self._log("stream_submitted", note="Timeline complete, awaiting reported endpoint")
        except Exception as exc:
            self._fail(exc)

    def _poll_status(self):
        while not self.stop_event.is_set():
            try:
                poll_started = time.monotonic()
                model = self.duet.model()
                poll_finished = time.monotonic()
                poll_ms = 1000 * (poll_finished - poll_started)
                pos = machine_position(model)
                status = model.get("state", {}).get("status")
                with self.lock:
                    self.machine = pos
                    self.machine_state = status
                    if axes_above_acceleration_cap(model):
                        raise RuntimeError("XY acceleration exceeds the live cap")
                    sf = model.get('move', {}).get('speedFactor')
                    self.speed_factor = sf if isinstance(sf, (int, float)) else None
                    poll_interval_ms = (1000 * (poll_finished - self.last_poll_monotonic)
                                        if self.last_poll_monotonic is not None else None)
                    self.last_poll_monotonic = poll_finished
                    self.last_poll_ms = poll_ms
                    self.max_poll_ms = max(self.max_poll_ms, poll_ms)
                    self.last_status_time = poll_finished
                    if self.frame_times and self.speed_factor != 1:
                        raise RuntimeError("Duet speed override changed during timed JSON playback")
                    if status in ("halted", "paused", "pausing", "off"):
                        raise RuntimeError(f"Machine changed to {status}; stopping the stream")
                    if pos["x"] is not None and pos["y"] is not None and self.sent_progress_mm >= 0:
                        track = self.active_track
                        if self.frame_times:
                            if track:
                                points, lengths, times = track
                                self.progress_mm = project_progress(points, lengths,
                                    (pos["x"], pos["y"]), self.progress_mm, self.sent_progress_mm)
                                idx = bisect.bisect_left(lengths, self.progress_mm)
                                if 0 < idx < len(lengths):
                                    u = (self.progress_mm-lengths[idx-1]) / (lengths[idx]-lengths[idx-1])
                                    source_t = times[idx-1] + u * (times[idx]-times[idx-1])
                                    self.machine_time = max(self.machine_time, min(self.sent_time, source_t/self.playback_factor))
                            self.estimated_lag = max(0., poll_finished - self.started - self.machine_time)
                            self.send_lag = max(0., self.sent_time - self.machine_time)
                        else:
                            self.progress_mm = project_progress(self.path, self.lengths,
                                (pos["x"], pos["y"]), self.progress_mm, self.sent_progress_mm)
                            self.estimated_lag = max(0., (self.latest_t - self.progress_mm / self.speed))
                            self.send_lag = max(0., self.sent_progress_mm / self.speed - self.progress_mm / self.speed)
                    elif self.frame_times:
                        raise RuntimeError("Lost reported XY during timeline playback")
                    self._log('status', event_ms=poll_ms, interval_ms=poll_interval_ms,
                              current_move=model.get("move", {}).get("currentMove"))
                    if self.finished_at is not None:
                        remaining = (self.sent_progress_mm if self.orbit_sections else self.lengths[-1]) - self.progress_mm
                        if remaining <= 0.5 and (not self.frame_times or (self.sim_complete and math.dist((pos["x"], pos["y"]), self.machine_endpoint) <= 0.5)):
                            self.playing = False
                            self._log('reported_endpoint', note='Object model reports endpoint; NOT independent physical feedback')
                            self.stop_event.set()
                            if self.runlog:
                                self.runlog.close()
                            return
                        if time.monotonic() - self.finished_at > 20:
                            self.playing = False
                            self._log('monitor_timeout', note='Submission complete but endpoint not reported after 20s; monitoring stopped')
                            self.stop_event.set()
                            if self.runlog:
                                self.runlog.close()
                            return
            except Exception as exc:
                self._fail(exc)
                return
            time.sleep(0.20)

    def _send_loop(self):
        if self.batching:
            return self._send_loop_batched()
        # BASELINE: same single-command stream as v1.2.2.
        try:
            while not self.stop_event.is_set():
                with self.lock:
                    if self.sim_complete and not self.queue:
                        self._log('stream_submitted', note='All commands submitted, not necessarily executed')
                        self.finished_at = time.monotonic()
                        self.playing = False
                        return
                    packet = self.queue[0] if self.queue else None
                    ahead = max(0., (self.sent_progress_mm - self.progress_mm) / self.speed)
                    max_ahead = CONFIG["maximum_queued_ahead_seconds"]
                    # Before any move is sent, initial progress is 0.
                    can_send = packet is not None and ahead < max_ahead
                if not can_send:
                    time.sleep(0.015)
                    continue
                timestamp, distance, xy = packet
                command = gcode_move(xy, self.feed)
                request_start = time.monotonic()
                self.duet.code(command, asynchronous=True)
                request_end = time.monotonic()
                duration_ms = 1000 * (request_end - request_start)
                with self.lock:
                    if not self.queue:
                        continue
                    self.queue.popleft()
                    self.commands_sent += 1
                    self.requests_sent += 1
                    self.last_batch_size = 1
                    self.sent_progress_mm = max(self.sent_progress_mm, distance)
                    self.last_command = command
                    self.last_send_ms = duration_ms
                    self.max_send_ms = max(self.max_send_ms, duration_ms)
                    self.last_send_interval_ms = (1000 * (request_end - self.last_send_monotonic)
                                                   if self.last_send_monotonic is not None else None)
                    self.last_send_monotonic = request_end
                    self._log('command', event_ms=duration_ms,
                              interval_ms=self.last_send_interval_ms,
                              note=f'X{xy[0]:.3f} Y{xy[1]:.3f}')
                # Even if DSF accepts codes instantly, status-based lead limits them.
                time.sleep(0.005)
        except Exception as exc:
            self._fail(exc)

    def _send_loop_batched(self):
        """Experimental batch sender. Bound by both count/wait and motion lead.

        No resampling or feed changes; packets preserve source order. OFF mode
        uses the original sender above. For safety we never resend after an
        ambiguous network failure. Queue progress is committed only on 2xx.
        """
        max_count = int(CONFIG["batch_max_moves"])
        max_wait = float(CONFIG["batch_max_wait_ms"]) / 1000.0
        if not 1 <= max_count <= 10 or not .01 <= max_wait <= 0.5:
            self._fail("Invalid batch settings; expected 1–10 moves and 10–500 ms")
            return
        try:
            while not self.stop_event.is_set():
                with self.lock:
                    if self.sim_complete and not self.queue:
                        self._log('stream_submitted', note='All commands submitted, not necessarily executed')
                        self.finished_at = time.monotonic()
                        self.playing = False
                        return
                    packets = []
                    if self.queue:
                        # First sample has existed for (now - source timestamp).
                        oldest_time = self.started + self.queue[0][0]
                        ready = (len(self.queue) >= max_count or
                                 self.sim_complete or
                                 time.monotonic() - oldest_time >= max_wait)
                        if ready:
                            # Limit total *submitted* trajectory lead, not merely
                            # the number of packets. This avoids long uninterruptible
                            # backlogs when batch sizes change.
                            max_ahead = float(CONFIG['maximum_queued_ahead_seconds'])
                            for packet in list(self.queue)[:max_count]:
                                new_lead = max(0.0, (packet[1] - self.progress_mm) / self.speed)
                                if new_lead > max_ahead and packets:
                                    break
                                if new_lead > max_ahead and not packets:
                                    # Still permit a single move if the *existing*
                                    # submitted lead is within the limit; otherwise
                                    # wait for the physical gantry to advance.
                                    old_lead = max(0.0, (self.sent_progress_mm - self.progress_mm) / self.speed)
                                    if old_lead >= max_ahead:
                                        break
                                packets.append(packet)
                if not packets:
                    time.sleep(0.015)
                    continue
                commands = [gcode_move(xy, self.feed) for _, _, xy in packets]
                request_start = time.monotonic()
                self.duet.code_batch(commands, asynchronous=True)
                request_end = time.monotonic()
                duration_ms = 1000 * (request_end - request_start)
                with self.lock:
                    # If Stop was pressed mid-HTTP, no new request will be sent,
                    # but this one could already be scheduled by DSF.
                    if self.stop_event.is_set():
                        return
                    for _ in packets:
                        if self.queue:
                            self.queue.popleft()
                    self.commands_sent += len(packets)
                    self.requests_sent += 1
                    self.last_batch_size = len(packets)
                    self.sent_progress_mm = max(self.sent_progress_mm, packets[-1][1])
                    self.last_command = commands[-1]
                    self.last_send_ms = duration_ms
                    self.max_send_ms = max(self.max_send_ms, duration_ms)
                    self.last_send_interval_ms = (1000 * (request_end - self.last_send_monotonic)
                                                   if self.last_send_monotonic is not None else None)
                    self.last_send_monotonic = request_end
                    self._log('batch', event_ms=duration_ms,
                              interval_ms=self.last_send_interval_ms,
                              note=f"moves={len(packets)} end_XY={packets[-1][2][0]:.3f},{packets[-1][2][1]:.3f}")
                time.sleep(0.005)
        except Exception as exc:
            self._fail(exc)

    def state(self, known_revision=None, trace_revision=None, trace_since=0):
        with self.lock:
            latest = self.latest_t
            return {
                "path_revision": self.path_revision,
                "orbit_pattern": bool(self.orbit_sections),
                "separate_machine_path": bool(self.original_lengths),
                "trace_revision": self.trace_revision,
                "trace_count": len(self.machine_trace),
                "machine_trace": self.machine_trace[trace_since:] if trace_revision == str(self.trace_revision)
                    else self.machine_trace[:],
                "timeline": bool(self.frame_times),
                "duration_s": self.frame_times[-1] if self.frame_times else None,
                "frame_index": self.frame_index,
                "playback_factor": self.playback_factor,
                "resample_tolerance_mm": self.resample_tolerance_mm,
                "lookahead_s": self.lookahead_s,
                "plan_factor": self.plan_factor,
                "source_frames": len(self.source_times),
                "planned_points": len(self.path),
                "original_path": [[round(x, 3), round(y, 3)] for x, y in self.original_path]
                    if self.original_path and self.original_path is not self.path and known_revision != str(self.path_revision) else None,
                "path": None if known_revision == str(self.path_revision) else
                    [[round(x, 3), round(y, 3)] for x, y in self.path],
                "path_length_mm": round(self.lengths[-1], 1) if self.lengths else 0,
                "box": self.box,
                "start": [round(v, 2) for v in self.machine_start] if self.path else None,
                "playing": self.playing, "positioning": self.positioning, "sim_complete": self.sim_complete,
                "mode": self.mode, "error": self.error,
                "sim_position": self.sim_head,
                "machine_position": self.machine,
                "machine_status": self.machine_state,
                "bridge_mode": self.bridge_mode,
                "connected": self.duet is not None and self.duet.connected,
                "duet_url": self.duet.base if self.duet else self.local_dsf_url,
                "elapsed_s": round(latest, 2),
                "sample_hz": self.rate, "sim_speed": self.speed, "feed_mm_min": self.feed,
                "samples_generated": self.samples_generated,
                "commands_sent": self.commands_sent,
                "requests_sent": self.requests_sent,
                "batching": self.batching,
                "last_batch_size": self.last_batch_size,
                "batch_max_moves": CONFIG["batch_max_moves"],
                "batch_max_wait_ms": CONFIG["batch_max_wait_ms"],
                "unsent_samples": self._unsent_count(),
                "estimated_lag_s": round(self.estimated_lag, 2),
                "submitted_ahead_s": round(self.send_lag, 2),
                "last_command": self.last_command,
                "machine_progress_mm": round(self.progress_mm, 1),
                "last_send_ms": round(self.last_send_ms, 1) if self.last_send_ms is not None else None,
                "max_send_ms": round(self.max_send_ms, 1),
                "last_send_interval_ms": round(self.last_send_interval_ms, 1) if self.last_send_interval_ms is not None else None,
                "last_poll_ms": round(self.last_poll_ms, 1) if self.last_poll_ms is not None else None,
                "max_poll_ms": round(self.max_poll_ms, 1),
                "speed_override_percent": round(self.speed_factor * 100, 1) if self.speed_factor is not None else None,
                "status_age_s": round(time.monotonic() - self.last_status_time, 2) if self.last_status_time is not None else None,
                "log_available": self.last_log_path is not None and self.last_log_path.is_file(),
            }
