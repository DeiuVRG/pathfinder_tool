from __future__ import annotations
from typing import List, Tuple, Optional

import math
import networkx as nx
from shapely.geometry import Polygon, LineString, MultiLineString, GeometryCollection

from helpers import Point2D, _dedup_sorted, euclid

def trapezoidal_path(outer: List[Point2D],
                     obstacles: List[List[Point2D]],
                     p_start: Point2D,
                     p_finish: Point2D):
    """
    Trapezoidal decomposition from obstacle vertices only.
    Build Q midpoints and connect between adjacent columns.
    Return (columns_x, qpoints, polyline_points).
    """
    outer_poly = Polygon(outer)
    holes = [Polygon(p) for p in obstacles]
    free_space = outer_poly
    if holes:
        from shapely.ops import unary_union
        free_space = outer_poly.difference(unary_union(holes))

    # columns X only from obstacle vertices
    xset = set()
    for poly in obstacles:
        for (x, _) in poly:
            xset.add(float(x))
    if not xset:
        raise RuntimeError("No obstacles - no columns to draw.")
    xs = sorted(_dedup_sorted(list(xset), eps=1e-6))

    class Column:
        __slots__ = ("x", "segments", "qpoints", "node_ids")
        def __init__(self, x):
            self.x = x
            self.segments: List[Tuple[float, float]] = []
            self.qpoints: List[Point2D] = []
            self.node_ids: List[int] = []

    columns: List[Column] = []
    ymin = min(p[1] for p in outer) - 1.0
    ymax = max(p[1] for p in outer) + 1.0

    for x in xs:
        col = Column(x)
        inter = free_space.intersection(LineString([(x, ymin), (x, ymax)]))

        def add_seg(y1, y2):
            y_lo, y_hi = (y1, y2) if y1 <= y2 else (y2, y1)
            if y_hi - y_lo <= 1e-6: return
            col.segments.append((y_lo, y_hi))
            col.qpoints.append((x, 0.5 * (y_lo + y_hi)))

        if inter.is_empty:
            pass
        elif isinstance(inter, LineString):
            a, b = list(inter.coords)[0], list(inter.coords)[-1]
            add_seg(a[1], b[1])
        else:
            for g in getattr(inter, "geoms", []):
                if isinstance(g, LineString):
                    a, b = list(g.coords)[0], list(g.coords)[-1]
                    add_seg(a[1], b[1])

        if col.segments: columns.append(col)

    if not columns:
        raise RuntimeError("No visible vertical segments from vertices.")

    # build graph on Q points
    G = nx.Graph()
    nid = 0
    for col in columns:
        col.node_ids = []
        for qp in col.qpoints:
            G.add_node(nid, pos=qp); col.node_ids.append(nid); nid += 1

    def seg_ok(a: Point2D, b: Point2D) -> bool:
        seg = LineString([a, b])
        return free_space.buffer(1e-8).covers(seg)

    for i in range(len(columns) - 1):
        L, R = columns[i], columns[i+1]
        for nl in L.node_ids:
            a = G.nodes[nl]["pos"]
            for nr in R.node_ids:
                b = G.nodes[nr]["pos"]
                if seg_ok(a, b):
                    G.add_edge(nl, nr, weight=euclid(a, b))

    def nearest_col_idx(x) -> int:
        best, bestdx = 0, 1e18
        for k, col in enumerate(columns):
            dx = abs(col.x - x)
            if dx < bestdx: best, bestdx = k, dx
        return best

    def nearest_q_in_col(pt: Point2D, col: Column) -> Optional[int]:
        if not col.node_ids: return None
        best, bestd = None, 1e18
        for nid in col.node_ids:
            q = G.nodes[nid]["pos"]
            d = euclid(pt, q)
            if d < bestd: best, bestd = nid, d
        return best

    start_id, finish_id = -1, -2
    G.add_node(start_id, pos=p_start)
    G.add_node(finish_id, pos=p_finish)

    cs = nearest_col_idx(p_start[0]); ns = nearest_q_in_col(p_start, columns[cs])
    cf = nearest_col_idx(p_finish[0]); nf = nearest_q_in_col(p_finish, columns[cf])
    if ns is None or nf is None:
        raise RuntimeError("Cannot connect START/FINISH to any column.")

    if seg_ok(p_start, G.nodes[ns]["pos"]):
        G.add_edge(start_id, ns, weight=euclid(p_start, G.nodes[ns]["pos"]))
    if seg_ok(p_finish, G.nodes[nf]["pos"]):
        G.add_edge(finish_id, nf, weight=euclid(p_finish, G.nodes[nf]["pos"]))

    try:
        node_path = nx.shortest_path(G, start_id, finish_id, weight="weight")
    except Exception:
        raise RuntimeError("No path found between START and FINISH.")

    columns_x = [c.x for c in columns]
    qpoints = [G.nodes[n]["pos"] for n in G.nodes if isinstance(n, int) and n >= 0]
    polyline = [G.nodes[n]["pos"] for n in node_path]
    return columns_x, qpoints, polyline
