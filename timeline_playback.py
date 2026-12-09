"""Timing estimates and scheduled XY intervals for a mapped camera recording."""
import math
from typing import NamedTuple


def validate_factor(factor):
    if isinstance(factor, bool) or not isinstance(factor, (int, float)) or not 0.001 <= factor <= 1:
        raise ValueError("Use a JSON playback speed between 0.001× and 1×")


def _corner_or_hold(dx, dy, ex, ey):
    # Zero-length edges, reversals, and turns of at least 45 degrees.
    return abs(dx * ey - dy * ex) >= dx * ex + dy * ey


MICRO_PAUSE_SECONDS = 0.15
PAUSE_MODES = ("idle", "pause", "paused")


def micro_pause_stitches(points, times, modes):
    """Map the arrival at a repeated XY to the next moving frame in the same stroke."""
    stitches = {}
    start = 0
    while start < len(points):
        end = start
        while end + 1 < len(points) and points[end + 1] == points[start]:
            end += 1
        target = end + 1
        if (0 < start < end and target < len(points)
                and times[end] - times[start] <= MICRO_PAUSE_SECONDS + 1e-9
                and modes[start] in ("line", "travel")
                and all(mode == modes[start] for mode in modes[start-1:target+1])):
            x, y = points[start]
            dx, dy = x - points[start-1][0], y - points[start-1][1]
            ex, ey = points[target][0] - x, points[target][1] - y
            if not _corner_or_hold(dx, dy, ex, ey):
                stitches[start] = target
        start = target
    return stitches


def stationary_pause_windows(points, times, modes):
    """Index only stationary time explicitly marked as a camera pause."""
    windows = []
    for i, mode in enumerate(modes[:-1]):
        if mode in PAUSE_MODES and points[i] == points[i+1]:
            if windows and windows[-1][1] == times[i]:
                windows[-1] = (windows[-1][0], times[i+1])
            else:
                windows.append((times[i], times[i+1]))
    return windows


def resampled_indices(path, times, tolerance):
    """Bound XY error at each original timestamp in mapped machine millimetres."""
    keep = {0, len(path) - 1}
    start = 0
    spans = []
    for i in range(1, len(path) - 1):
        ax, ay = path[i - 1]
        bx, by = path[i]
        cx, cy = path[i + 1]
        dx, dy = bx - ax, by - ay
        ex, ey = cx - bx, cy - by
        if _corner_or_hold(dx, dy, ex, ey) or i - start >= 64:
            keep.add(i)
            spans.append((start, i))
            start = i
    spans.append((start, len(path) - 1))
    return _simplify_spans(path, times, tolerance, spans, keep)


def _simplify_spans(path, parameter, tolerance, spans, keep):
    """Split a chord at its largest interpolation error until all spans fit."""
    while spans:
        start, end = spans.pop()
        if end <= start + 1:
            continue
        ax, ay = path[start]
        bx, by = path[end]
        span = parameter[end] - parameter[start]
        worst_error = 0.
        split = start
        for i in range(start + 1, end):
            u = (parameter[i] - parameter[start]) / span
            x, y = path[i]
            error = math.hypot(x - (ax + u * (bx - ax)), y - (ay + u * (by - ay)))
            if error > worst_error:
                worst_error, split = error, i
        # A moving loop must never turn into a stationary hold.
        if worst_error > tolerance or (path[start] == path[end] and worst_error > 0):
            keep.add(split)
            spans.extend(((start, split), (split, end)))
    return sorted(keep)


def _forward_windows(path, times, window):
    """Group consecutive forward moves. Holds and sharp turns end a group."""
    min_direction_cosine = math.cos(math.radians(30))
    start = 0
    while start < len(path) - 1:
        end = start + 1
        ax, ay = path[start]
        dx, dy = path[end][0] - ax, path[end][1] - ay
        first_length = math.hypot(dx, dy)
        if first_length:
            # Prevent a gradual U-turn from being treated as forward motion,
            # even at a large tolerance. Pin abrupt corners at their timestamp.
            previous_dx, previous_dy = dx, dy
            while end + 1 < len(path) and times[end + 1] - times[start] <= window:
                ex = path[end + 1][0] - path[end][0]
                ey = path[end + 1][1] - path[end][1]
                edge_length = math.hypot(ex, ey)
                if (_corner_or_hold(previous_dx, previous_dy, ex, ey)
                        or dx * ex + dy * ey < first_length * edge_length * min_direction_cosine):
                    break
                previous_dx, previous_dy = ex, ey
                end += 1

        yield start, end
        start = end


def lookahead_geometry(path, times, lengths, tolerance, window):
    """Fit the stroke spatially while keeping the source times of retained points."""
    keep = [0]
    for start, end in _forward_windows(path, times, window):
        indices = _simplify_spans(path, lengths, tolerance, [(start, end)], {start, end})
        keep.extend(indices[1:])
    return [path[i] for i in keep], [times[i] for i in keep]


def shared_feed_times(path, times, window):
    """Spend the original window duration in proportion to each retained chord's length."""
    clock = times.copy()
    for start, end in _forward_windows(path, times, window):
        if end == start + 1:
            continue
        lengths = [math.dist(path[i], path[i+1]) for i in range(start, end)]
        seconds_per_mm = (times[end] - times[start]) / sum(lengths)
        distance = 0.
        for i in range(start+1, end):
            distance += lengths[i-start-1]
            clock[i] = times[start] + distance * seconds_per_mm
    return clock


def lookahead_plan(path, times, lengths, tolerance, window):
    points, clock = lookahead_geometry(path, times, lengths, tolerance, window)
    return points, shared_feed_times(points, clock, window)


def _move_parts(distance, duration, lead, feed_limit):
    # Match the sender's allowance even when the feed cap extends a move.
    return max(1, math.ceil(max(duration, distance * 60 / feed_limit) / (lead / 2)))


def timing_preview(path, times, factor, feed_limit, acceleration_limit, lead):
    validate_factor(factor)
    peak_speed = peak_accel = 0.
    speed_count = accel_count = 0
    first_speed = first_accel = None
    flagged = []
    gcode_moves = 0
    previous_velocity = (0., 0.)
    previous_dt = 0.
    for i in range(1, len(times)):
        dt = (times[i] - times[i - 1]) / factor
        vx, vy = ((b - a) / dt for a, b in zip(path[i - 1], path[i]))
        distance = math.dist(path[i - 1], path[i])
        speed = distance / dt
        if distance:
            gcode_moves += _move_parts(distance, dt, lead, feed_limit)
        accel = max(abs(vx - previous_velocity[0]), abs(vy - previous_velocity[1])) * 2 / (dt + previous_dt)
        if i == len(times) - 1:
            accel = max(accel, 2 * max(abs(vx), abs(vy)) / dt)
        if speed * 60 > feed_limit:
            speed_count += 1
            if first_speed is None:
                first_speed = times[i - 1]
        if accel > acceleration_limit:
            accel_count += 1
            if first_accel is None:
                first_accel = times[i - 1]
        if accel > acceleration_limit or speed * 60 > feed_limit:
            if flagged and flagged[-1][1] == i - 1:
                flagged[-1][1] = i
            else:
                flagged.append([i-1, i])
        peak_speed = max(peak_speed, speed)
        peak_accel = max(peak_accel, accel)
        previous_velocity, previous_dt = (vx, vy), dt
    return dict(flagged=flagged, gcode_moves=gcode_moves, duration_s=times[-1] / factor, peak_speed=peak_speed, peak_accel=peak_accel,
                speed_count=speed_count, accel_count=accel_count, first_speed=first_speed,
                first_accel=first_accel, speed_limit=feed_limit / 60, accel_limit=acceleration_limit)


class Interval(NamedTuple):
    start: float
    end: float
    distance: float
    command: str


def scheduled_intervals(path, times, lengths, factor, lead, feed_limit):
    """Keep every moving frame endpoint. Coalesce stationary time and split long moves."""
    i = 0
    while i < len(times) - 1:
        j = i + 1
        start = times[i] / factor
        if path[i] == path[j]:
            while j + 1 < len(path) and path[j + 1] == path[i]:
                j += 1
            yield Interval(start, times[j] / factor, lengths[j], "")
        else:
            duration = (times[j] - times[i]) / factor
            distance = math.dist(path[i], path[j])
            feed = (distance / duration) * 60
            feed = min(feed, feed_limit)
            if not math.isfinite(feed) or feed <= 0:
                raise ValueError("Invalid movement feed")
            # Bound individual moves even when a camera interval calls for a large jump.
            parts = _move_parts(distance, duration, lead, feed_limit)
            for part in range(1, parts + 1):
                u = part / parts
                x, y = (a + (b - a) * u for a, b in zip(path[i], path[j]))
                command = f"G53 G1 X{x:.5f} Y{y:.5f} F{feed:.8f}"
                yield Interval(start + duration * (part - 1) / parts,
                               times[j] / factor if part == parts else start + duration * u,
                               lengths[j] if part == parts else lengths[i] + distance * u, command)
        i = j
