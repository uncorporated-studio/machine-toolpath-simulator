"""Timing estimates and scheduled XY intervals for a mapped camera recording."""
import math
from typing import NamedTuple


def validate_factor(factor):
    if isinstance(factor, bool) or not isinstance(factor, (int, float)) or not 0.001 <= factor <= 1:
        raise ValueError("Use a JSON playback speed between 0.001× and 1×")


def timing_preview(path, times, factor, feed_limit, acceleration_limit):
    validate_factor(factor)
    peak_speed = peak_accel = 0.
    speed_count = accel_count = 0
    first_speed = first_accel = None
    flagged = []
    previous_velocity = (0., 0.)
    previous_dt = 0.
    for i in range(1, len(times)):
        dt = (times[i] - times[i - 1]) / factor
        vx, vy = ((b - a) / dt for a, b in zip(path[i - 1], path[i]))
        speed = math.dist(path[i - 1], path[i]) / dt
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
    return dict(flagged=flagged, duration_s=times[-1] / factor, peak_speed=peak_speed, peak_accel=peak_accel,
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
            parts = max(1, math.ceil(max(duration, distance * 60 / feed) / (lead / 2)))
            for part in range(1, parts + 1):
                u = part / parts
                x, y = (a + (b - a) * u for a, b in zip(path[i], path[j]))
                command = f"G53 G1 X{x:.5f} Y{y:.5f} F{feed:.8f}"
                yield Interval(start + duration * (part - 1) / parts,
                               start + duration * u, lengths[i] + distance * u, command)
        i = j
