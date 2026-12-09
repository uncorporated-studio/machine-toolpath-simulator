"""Drawing pattern in machine millimetres. One call to arc() is one Duet move."""
import math
from dataclasses import dataclass

RADIUS_MM = 10.0
FEED_MM_MIN = 2000.0
ARCS_PER_TURN = 32


@dataclass(frozen=True)
class Circle:
    anchor: tuple
    center: tuple

    @classmethod
    def at(cls, anchor, bounds):
        """Place the circumference through the anchor, keeping the entire circle inside XY."""
        x, y = anchor
        left, right, bottom, top = bounds
        r = RADIUS_MM
        xmin, xmax, ymin, ymax = left + r, right - r, bottom + r, top - r
        error = f"No room for the {r:g} mm orbit at this XY inside the work area"
        if xmin > xmax or ymin > ymax:
            raise ValueError(error)
        for cx, cy in ((x+r, y), (x-r, y), (x, y+r), (x, y-r)):
            if xmin <= cx <= xmax and ymin <= cy <= ymax:
                return cls(anchor, (cx, cy))
        # Near an edge the centre may need a diagonal offset. The inset
        # rectangle contains every possible centre for a full circle.
        near = (min(xmax, max(xmin, x)), min(ymax, max(ymin, y)))
        far = (max((xmin, xmax), key=lambda v: abs(v-x)),
               max((ymin, ymax), key=lambda v: abs(v-y)))
        if math.dist(anchor, near) > r or math.dist(anchor, far) < r:
            raise ValueError(error)
        for _ in range(50):
            mid = tuple((a+b)/2 for a, b in zip(near, far))
            if math.dist(anchor, mid) < r:
                near = mid
            else:
                far = mid
        return cls(anchor, far)

    def _offset(self, index):
        cx, cy = self.center
        dx, dy = self.anchor[0] - cx, self.anchor[1] - cy
        angle = math.tau * (index % ARCS_PER_TURN) / ARCS_PER_TURN
        c, s = math.cos(angle), math.sin(angle)
        return dx*c - dy*s, dx*s + dy*c

    def arc(self, index):
        cx, cy = self.center
        u, v = self._offset(index)
        ex, ey = self._offset(index + 1)
        end = (cx + ex, cy + ey) if (index + 1) % ARCS_PER_TURN else self.anchor
        command = f"G53 G3 X{end[0]:.5f} Y{end[1]:.5f} I{-u:.5f} J{-v:.5f} F{FEED_MM_MIN:g}"
        return end, command

    def reported_arc_progress(self, xy, previous, submitted):
        """Unwrap a reported position within the outstanding (sub-half-turn) window."""
        cx, cy = self.center
        x, y = xy[0] - cx, xy[1] - cy
        if abs(math.hypot(x, y) - RADIUS_MM) > 0.2:
            return previous
        origin = math.atan2(self.anchor[1] - cy, self.anchor[0] - cx)
        phase = (math.atan2(y, x) - origin) * ARCS_PER_TURN / math.tau
        advance = math.remainder(phase - previous, ARCS_PER_TURN)
        return min(submitted, previous + advance) if 0 < advance <= submitted - previous + .01 else previous

    @property
    def arc_length(self):
        return math.tau * RADIUS_MM / ARCS_PER_TURN
