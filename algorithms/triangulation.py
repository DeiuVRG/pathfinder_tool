from __future__ import annotations
from dataclasses import dataclass
from typing import Dict, List, Tuple

import math
import networkx as nx
import triangle as tr
from shapely.geometry import Polygon, Point

from helpers import Point2D, centroid, euclid

@dataclass
class TriangleCell:
    idx: int
    verts: Tuple[int, int, int]
    pts: Tuple[Point2D, Point2D, Point2D]
    c: Point2D
    bbox: Tuple[float, float, float, float]

def triangulation_path(pslg: dict,
                       p_start: Point2D,
                       p_finish: Point2D):
    """
    Run constrained triangulation with 'triangle', build centroid graph,
    connect START/FINISH, and compute shortest path.
    Returns: (cells, centroid_nodes, path_node_ids)
    """
    T = tr.triangulate(pslg, "pDQ")
    if "triangles" not in T:
        raise RuntimeError("Triangulation produced no triangles.")

    vertices = [tuple(map(float, v)) for v in T["vertices"]]
    tris_idx = [tuple(map(int, tri)) for tri in T["triangles"]]

    tri_cells: List[TriangleCell] = []
    tri_polys: Dict[int, Polygon] = {}
    for i, (a, b, c) in enumerate(tris_idx):
        pts = (vertices[a], vertices[b], vertices[c])
        ctd = centroid(list(pts))
        tri_polys[i] = Polygon(pts)
        minx = min(p[0] for p in pts); maxx = max(p[0] for p in pts)
        miny = min(p[1] for p in pts); maxy = max(p[1] for p in pts)
        tri_cells.append(TriangleCell(i, (a, b, c), pts, ctd, (minx, miny, maxx, maxy)))

    # adjacency graph by shared edges
    G = nx.Graph()
    for cell in tri_cells:
        G.add_node(cell.idx, pos=cell.c)
    edge_to_tri: Dict[Tuple[int,int], int] = {}
    for cell in tri_cells:
        a,b,c = cell.verts
        for u,v in ((a,b),(b,c),(c,a)):
            key = tuple(sorted((u,v)))
            if key in edge_to_tri:
                j = edge_to_tri[key]
                d = euclid(tri_cells[j].c, cell.c)
                G.add_edge(j, cell.idx, weight=d)
            else:
                edge_to_tri[key] = cell.idx

    # locate triangles for S/F by containment
    pS = Point(p_start); pF = Point(p_finish)
    tri_s = next((i for i,poly in tri_polys.items() if poly.contains(pS) or poly.touches(pS)), None)
    tri_f = next((i for i,poly in tri_polys.items() if poly.contains(pF) or poly.touches(pF)), None)
    if tri_s is None or tri_f is None:
        raise RuntimeError("START/FINISH not inside triangulated free space.")

    # connect S/F
    start_id, finish_id = -1, -2
    G.add_node(start_id, pos=p_start); G.add_node(finish_id, pos=p_finish)
    G.add_edge(start_id, tri_s, weight=euclid(p_start, tri_cells[tri_s].c))
    G.add_edge(finish_id, tri_f, weight=euclid(p_finish, tri_cells[tri_f].c))

    node_path = nx.shortest_path(G, start_id, finish_id, weight="weight")

    centroid_nodes = {cell.idx: cell.c for cell in tri_cells}
    path_nodes = [n for n in node_path if n >= 0]
    return tri_cells, centroid_nodes, path_nodes
