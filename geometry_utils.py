from __future__ import annotations
from typing import List, Tuple, Dict

from shapely.geometry import Polygon, Point

from helpers import Point2D, ensure_ccw

def build_pslg(outer: List[Point2D], obstacles: List[List[Point2D]]):
    """Build a PSLG dict for 'triangle' library."""
    outer_poly = Polygon(outer)
    for poly in obstacles:
        if not Polygon(poly).within(outer_poly):
            raise ValueError("Obstacle outside outer boundary.")

    verts: List[Point2D] = []
    segs: List[Tuple[int, int]] = []

    def push_ring(ring: List[Point2D]):
        base = len(verts)
        verts.extend(ring)
        for i in range(len(ring)):
            segs.append((base + i, base + (i + 1) % len(ring)))

    push_ring(ensure_ccw(outer))
    for poly in obstacles:
        push_ring(ensure_ccw(poly))

    holes = []
    for poly in obstacles:
        rp = Polygon(poly).representative_point()
        holes.append((float(rp.x), float(rp.y)))

    return {"vertices": verts, "segments": segs, "holes": holes}

def point_in_free_space(p: Point2D, outer: List[Point2D], obstacles: List[List[Point2D]]) -> bool:
    """Check if point is inside outer and outside every obstacle."""
    P = Point(p)
    if not P.within(Polygon(outer)):
        return False
    for ob in obstacles:
        if P.within(Polygon(ob)):
            return False
    return True
