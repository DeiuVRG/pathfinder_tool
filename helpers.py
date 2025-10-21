from __future__ import annotations
from typing import List, Tuple, Dict

Point2D = Tuple[float, float]

def ensure_ccw(points: List[Point2D]) -> List[Point2D]:
    """Ensure counter-clockwise orientation (shoelace)."""
    area2 = 0.0
    n = len(points)
    for i in range(n):
        x1, y1 = points[i]
        x2, y2 = points[(i + 1) % n]
        area2 += x1 * y2 - x2 * y1
    return points if area2 > 0 else list(reversed(points))

def centroid(tri: List[Point2D]) -> Point2D:
    (x1, y1), (x2, y2), (x3, y3) = tri
    return ((x1 + x2 + x3) / 3.0, (y1 + y2 + y3) / 3.0)

def _dedup_sorted(xs: List[float], eps: float = 1e-9) -> List[float]:
    xs.sort()
    out: List[float] = []
    for x in xs:
        if not out or abs(x - out[-1]) > eps:
            out.append(x)
    return out

def euclid(a: Point2D, b: Point2D) -> float:
    import math
    return math.hypot(a[0]-b[0], a[1]-b[1])
