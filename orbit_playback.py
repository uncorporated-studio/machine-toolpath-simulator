"""Partition recorded camera playback at orbit signals before fitting tracking moves."""
import math
from dataclasses import dataclass
from itertools import accumulate

from orbit_pattern import Circle
from timeline_playback import PAUSE_MODES, lookahead_geometry, resampled_indices, shared_feed_times


def distances(points, start=0.):
    return list(accumulate((math.dist(a, b) for a, b in zip(points, points[1:])), initial=start))


@dataclass
class Track:
    points: list
    times: list
    # Source timestamp immediately before the first target, for resuming tracking.
    previous_time: float


@dataclass
class Orbit:
    circle: Circle
    start: float
    end: float
    # After an orbit, idle/paused frames hold the last physical arc endpoint.
    hold_until: float


def tracking_plan(points, times, stitches, start, end, tolerance, window):
    """Keep stitched XY endpoints, then share timing across consecutive forward moves."""
    xy, clock = [points[start]], [times[start]]
    cursor = start

    def append_span(last):
        if last <= cursor:
            return
        span, ts = points[cursor:last+1], times[cursor:last+1]
        if tolerance and window:
            span, ts = lookahead_geometry(span, ts, distances(span), tolerance, window)
        elif tolerance:
            keep = resampled_indices(span, ts, tolerance)
            span, ts = [span[k] for k in keep], [ts[k] for k in keep]
        xy.extend(span[1:])
        clock.extend(ts[1:])

    for i in range(start, end):
        if i in stitches:
            append_span(i)
            cursor = stitches[i]
            xy.append(points[cursor])
            clock.append(times[cursor])
    append_span(end-1)
    if window:
        clock = shared_feed_times(xy, clock, window)
    return xy, clock


def sections(points, times, modes, anchor, bounds, tolerance, window, stitches):
    result = []
    i = 0
    while i < len(points):
        start = i
        if modes[i] == "orbit":
            while i < len(points) and modes[i] == "orbit":
                i += 1
            end = times[min(i, len(times)-1)]
            while i < len(points) and modes[i] in PAUSE_MODES:
                i += 1
            # Consecutive orbit/hold/orbit sections keep the same circle.
            circle = result[-1].circle if result and isinstance(result[-1], Orbit) else Circle.at(anchor, bounds)
            result.append(Orbit(circle, times[start], end, times[min(i, len(times)-1)]))
        else:
            while i < len(points) and modes[i] != "orbit":
                i += 1
            xy, clock = tracking_plan(points, times, stitches, start, i, tolerance, window)
            result.append(Track(xy, clock, times[max(0, start-1)]))
            anchor = xy[-1]
    return result
