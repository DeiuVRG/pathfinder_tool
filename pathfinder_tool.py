from __future__ import annotations

import csv
import math
import os
import tkinter as tk
from tkinter import filedialog, messagebox
from tkinter import ttk
from dataclasses import dataclass
from typing import Any, Dict, List, Optional, Tuple, TYPE_CHECKING

# ---- Type hints only (no runtime dependency) ----
if TYPE_CHECKING:
    from shapely.geometry import Polygon as PolygonType, Point as PointType, LineString as LineStringType
else:
    PolygonType = Any
    PointType = Any
    LineStringType = Any

# ---- External deps ----
try:
    import triangle as tr
except Exception:
    tr = None

try:
    from shapely.geometry import GeometryCollection, LineString, MultiLineString, Point, Polygon
    from shapely.ops import unary_union
except Exception:
    Polygon = Point = LineString = MultiLineString = GeometryCollection = None  # type: ignore

try:
    import networkx as nx
except Exception:
    nx = None


Point2D = Tuple[float, float]


# ---------- helpers ----------
def ensure_ccw(points: List[Point2D]) -> List[Point2D]:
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


def _dedup_sorted(xs: List[float], eps=1e-9) -> List[float]:
    xs.sort()
    out: List[float] = []
    for x in xs:
        if not out or abs(x - out[-1]) > eps:
            out.append(x)
    return out


@dataclass
class TriangleCell:
    idx: int
    verts: Tuple[int, int, int]
    pts: Tuple[Point2D, Point2D, Point2D]
    c: Point2D
    bbox: Tuple[float, float, float, float]


# ---------- app ----------
class ToolApp(tk.Tk):
    def __init__(self, W=1100, H=700, pad=40):
        super().__init__()
        self.title("2D Obstacle Mapper • Triangulation & Trapezoidal")
        self.geometry(f"{W}x{H+80}")
        self.minsize(900, 560)
        self.configure(bg="#0b1220")
        self.resizable(True, True)

        # ttk styling – dark with good contrast
        self.style = ttk.Style(self)
        try:
            self.style.theme_use("clam")
        except Exception:
            pass
        self.style.configure(
            "TButton",
            padding=8,
            font=("Inter", 10),
            foreground="#ffffff",
            background="#1f2937",
            borderwidth=0,
            relief="flat",
        )
        self.style.map(
            "TButton",
            foreground=[("disabled", "#94a3b8"), ("active", "#ffffff"), ("pressed", "#ffffff")],
            background=[("disabled", "#1f2937"), ("active", "#334155"), ("pressed", "#0ea5b8")],
        )
        self.style.configure(
            "Accent.TButton",
            padding=8,
            font=("Inter", 10, "bold"),
            foreground="#0b1220",
            background="#22d3ee",
            borderwidth=0,
        )
        self.style.map(
            "Accent.TButton",
            foreground=[("disabled", "#0b1220"), ("active", "#0b1220")],
            background=[("disabled", "#38bdf8"), ("active", "#06b6d4"), ("pressed", "#0891b2")],
        )

        # Canvas
        self.W, self.H, self.pad = W, H, pad
        self.canvas = tk.Canvas(self, bg="#0d1b1e", width=W, height=H, highlightthickness=0)
        self.canvas.pack(side=tk.TOP, fill=tk.BOTH, expand=True)

        # Cursor coordinates (top-right overlay)
        self.coord_var = tk.StringVar(value="(— cm, — cm)")
        self.coord_lbl = ttk.Label(
            self.canvas,
            textvariable=self.coord_var,
            foreground="#e5e7eb",
            background="#0d1b1e",
            font=("Consolas", 10),
        )
        self.coord_lbl.place(relx=1.0, x=-10, y=10, anchor="ne")

        # Controls bar
        bar = ttk.Frame(self, padding=(8, 6))
        bar.pack(side=tk.BOTTOM, fill=tk.X)

        left = ttk.Frame(bar)
        left.pack(side=tk.LEFT)
        ttk.Button(left, text="Obstacol nou", command=self.start_obstacle).pack(side=tk.LEFT, padx=4)
        ttk.Button(left, text="Închide obstacol", command=self.close_obstacle).pack(side=tk.LEFT, padx=4)
        ttk.Button(left, text="Undo punct", command=self.undo_point).pack(side=tk.LEFT, padx=4)
        ttk.Button(left, text="Alege START", command=lambda: self.set_pick_mode("start")).pack(side=tk.LEFT, padx=8)
        ttk.Button(left, text="Alege FINISH", command=lambda: self.set_pick_mode("finish")).pack(side=tk.LEFT, padx=4)
        ttk.Button(left, text="Reset puncte", command=self.reset_sf).pack(side=tk.LEFT, padx=8)

        right = ttk.Frame(bar)
        right.pack(side=tk.RIGHT)
        ttk.Button(right, text="Importă hartă (CSV)", command=self.import_csv, style="TButton").pack(side=tk.LEFT, padx=6)
        ttk.Button(right, text="Salvează hartă (CSV)", command=self.save_csv, style="Accent.TButton").pack(
            side=tk.LEFT, padx=6
        )
        self.btn_run_trap = ttk.Button(
            right, text="Trapezoidal (Q-midpoint)", command=self.run_trapezoidal, state=tk.DISABLED, style="Accent.TButton"
        )
        self.btn_run_trap.pack(side=tk.LEFT, padx=6)
        self.btn_run_tri = ttk.Button(
            right, text="Triangulare (centroizi)", command=self.run_tri, state=tk.DISABLED, style="Accent.TButton"
        )
        self.btn_run_tri.pack(side=tk.LEFT, padx=6)
        ttk.Button(right, text="Clear", command=self.clear_all).pack(side=tk.LEFT, padx=6)

        # Workspace exterior
        self.outer = ensure_ccw(
            [
                (pad, H - pad),
                (W * 0.06, pad * 2),
                (W * 0.5, pad),
                (W - pad, H * 0.2),
                (W - pad * 1.5, H - pad * 0.8),
            ]
        )

        # Physical scale (cm)
        self.width_cm = 200.0
        self.height_cm = 120.0
        self.scale_x = self.W / self.width_cm
        self.scale_y = self.H / self.height_cm

        # State
        self.current: List[Point2D] = []
        self.obstacles: List[List[Point2D]] = []

        # Triangulation overlays
        self.tri_cells: List[TriangleCell] = []
        self.centroid_nodes: Dict[int, Point2D] = {}
        self.path_tri: List[int] = []

        # Trapezoidal overlays
        self.trap_columns_x: List[float] = []
        self.trap_qpoints: List[Point2D] = []
        self.path_trap: List[Point2D] = []

        # Start/Finish
        self.pick_mode: Optional[str] = None
        self.p_start: Optional[Point2D] = None
        self.p_finish: Optional[Point2D] = None

        # Events
        self.drawing_enabled = False
        self.canvas.bind("<Button-1>", self.on_left_click)
        self.canvas.bind("<Double-Button-1>", lambda e: self.close_obstacle())
        self.canvas.bind("<Motion>", self.on_mouse_move)
        self.canvas.bind("<Configure>", self.on_resize)

        self._draw_state()

    # ---------- basic drawing ----------
    def _draw_state(self):
        self.canvas.delete("all")
        self._draw_axes()
        self._draw_polygon(self.outer, outline="#2dd4bf", width=3, fill="")
        for poly in self.obstacles:
            self._draw_polygon(poly, outline="#f59e0b", width=2, fill="#0ea5b8")

        if self.current:
            self._draw_polyline(self.current, "#fde047", 2)
            for p in self.current:
                self._dot(p, "#fde047")

        if self.p_start:
            self._dot(self.p_start, "#22c55e", r=6)
            xs, ys = self._px_to_cm(self.p_start)
            self.canvas.create_text(
                self.p_start[0] + 10,
                self.p_start[1],
                text=f"START ({xs:.1f}cm,{ys:.1f}cm)",
                fill="#cbd5e1",
                anchor="w",
                font=("Consolas", 10),
            )
        if self.p_finish:
            self._dot(self.p_finish, "#ef4444", r=6)
            xf, yf = self._px_to_cm(self.p_finish)
            self.canvas.create_text(
                self.p_finish[0] + 10,
                self.p_finish[1],
                text=f"FINISH ({xf:.1f}cm,{yf:.1f}cm)",
                fill="#cbd5e1",
                anchor="w",
                font=("Consolas", 10),
            )

        # triangulation overlay
        if self.path_tri:
            for cell in self.tri_cells:
                self._draw_polygon([*cell.pts], outline="#8b5cf6", width=1, dash=(2, 2), fill="")
            for c in self.centroid_nodes.values():
                self._dot(c, "#93c5fd", r=3)
            polyline = [self.centroid_nodes[i] for i in self.path_tri]
            if self.p_start:
                polyline.insert(0, self.p_start)
            if self.p_finish:
                polyline.append(self.p_finish)
            self._draw_polyline(polyline, "#22c55e", 4)

        # trapezoidal overlay
        if self.path_trap:
            for x in self.trap_columns_x:
                self.canvas.create_line(x, self.pad / 2, x, self.H - self.pad / 2, fill="#64748b", dash=(2, 4))
            for q in self.trap_qpoints:
                self._dot(q, "#fde68a", r=4)
            self._draw_polyline(self.path_trap, "#38bdf8", 4)

        enabled = self.p_start is not None and self.p_finish is not None
        self.btn_run_tri.config(state=(tk.NORMAL if enabled else tk.DISABLED))
        self.btn_run_trap.config(state=(tk.NORMAL if enabled else tk.DISABLED))

        # re-place coord label (keep top-right after clear)
        self.coord_lbl.lift()
        self.coord_lbl.place(relx=1.0, x=-10, y=10, anchor="ne")

    def _draw_axes(self):
        self.canvas.create_line(0, self.H - 1, self.W, self.H - 1, fill="#475569", width=2)
        self.canvas.create_line(1, 0, 1, self.H, fill="#475569", width=2)
        step_cm = 10.0
        n_xticks = int(self.width_cm // step_cm)
        for i in range(n_xticks + 1):
            x = i * step_cm * self.scale_x
            self.canvas.create_line(x, self.H - 6, x, self.H, fill="#475569")
            self.canvas.create_text(
                x + 2, self.H - 18, text=f"{int(i * step_cm)}", anchor="nw", fill="#94a3b8", font=("Consolas", 9)
            )
        n_yticks = int(self.height_cm // step_cm)
        for j in range(n_yticks + 1):
            y = self.H - j * step_cm * self.scale_y
            self.canvas.create_line(0, y, 6, y, fill="#475569")
            self.canvas.create_text(8, y - 2, text=f"{int(j * step_cm)}", anchor="sw", fill="#94a3b8", font=("Consolas", 9))
        self.canvas.create_text(8, 14, text="OY (cm)", fill="#94a3b8", anchor="nw", font=("Consolas", 9))
        self.canvas.create_text(self.W - 60, self.H - 20, text="OX (cm)", fill="#94a3b8", anchor="nw", font=("Consolas", 9))

    # primitive draw helpers
    def _draw_polygon(self, pts, outline="#fff", fill="", width=1, dash=None):
        flat = [v for p in pts for v in p]
        self.canvas.create_polygon(*flat, outline=outline, fill=fill, width=width, dash=dash if dash else ())

    def _draw_polyline(self, pts, color="#fff", width=2):
        if len(pts) > 1:
            flat = [v for p in pts for v in p]
            self.canvas.create_line(*flat, fill=color, width=width, smooth=False)

    def _dot(self, p: Point2D, color="#fff", r=4):
        x, y = p
        self.canvas.create_oval(x - r, y - r, x + r, y + r, fill=color, outline="")

    # ---------- coord transforms ----------
    def _cm_to_px(self, x_cm: float, y_cm: float) -> Point2D:
        return x_cm * self.scale_x, self.H - y_cm * self.scale_y

    def _px_to_cm(self, p: Point2D) -> Tuple[float, float]:
        return p[0] / self.scale_x, (self.H - p[1]) / self.scale_y

    # ---------- events ----------
    def on_mouse_move(self, event):
        x_cm = event.x / self.scale_x
        y_cm = (self.H - event.y) / self.scale_y
        self.coord_var.set(f"({x_cm:.1f} cm, {y_cm:.1f} cm)")

    def on_resize(self, event):
        if event.width <= 1 or event.height <= 1:
            return
        oldW, oldH = self.W, self.H
        if event.width == oldW and event.height == oldH:
            return
        sx, sy = event.width / oldW, event.height / oldH
        self.W, self.H = event.width, event.height
        self.scale_x = self.W / self.width_cm
        self.scale_y = self.H / self.height_cm

        def scale_pts(pts: List[Point2D]) -> List[Point2D]:
            return [(p[0] * sx, p[1] * sy) for p in pts]

        self.outer = scale_pts(self.outer)
        self.current = scale_pts(self.current)
        self.obstacles = [scale_pts(poly) for poly in self.obstacles]
        if self.p_start:
            self.p_start = (self.p_start[0] * sx, self.p_start[1] * sy)
        if self.p_finish:
            self.p_finish = (self.p_finish[0] * sx, self.p_finish[1] * sy)

        # invalidate overlays
        self.tri_cells = []
        self.centroid_nodes = {}
        self.path_tri = []
        self.trap_columns_x = []
        self.trap_qpoints = []
        self.path_trap = []

        self._draw_state()

    # ---------- interactions ----------
    def start_obstacle(self):
        if self.current:
            messagebox.showinfo("Info", "Închide obstacolul curent înainte de a începe altul.")
            return
        self.drawing_enabled = True
        self.pick_mode = None
        self.current = []
        self._draw_state()

    def set_pick_mode(self, mode: str):
        if self.current:
            messagebox.showinfo("Info", "Închide obstacolul curent înainte de a alege Start/Finish.")
            return
        self.pick_mode = mode
        self.drawing_enabled = False

    def on_left_click(self, event):
        p = (event.x, event.y)
        if self.drawing_enabled:
            self.current.append(p)
            self._draw_state()
            return
        if self.pick_mode in ("start", "finish"):
            if not self._point_in_free_space(p):
                messagebox.showerror("Punct invalid", "Alege un punct în spațiul liber.")
                return
            if self.pick_mode == "start":
                self.p_start = p
            else:
                self.p_finish = p
            self.pick_mode = None
            self._draw_state()

    def undo_point(self):
        if self.current:
            self.current.pop()
            self._draw_state()

    def close_obstacle(self):
        if not self.drawing_enabled:
            return
        if len(self.current) < 3:
            messagebox.showwarning("Atenție", "Minim 3 puncte.")
            return
        poly = ensure_ccw(self.current)
        if Polygon is not None:
            if not Polygon(poly).is_valid:
                messagebox.showerror("Eroare", "Poligon invalid (auto-intersecții).")
                return
            if not Polygon(poly).within(Polygon(self.outer)):
                messagebox.showerror("Eroare", "Obstacolul trebuie să fie în interiorul cadrului.")
                return
        self.obstacles.append(poly)
        self.current = []
        self.drawing_enabled = False
        self._draw_state()

    def reset_sf(self):
        self.p_start = None
        self.p_finish = None
        self.path_tri = []
        self.path_trap = []
        self._draw_state()

    def clear_all(self):
        self.current = []
        self.obstacles = []
        self.tri_cells = []
        self.centroid_nodes = {}
        self.path_tri = []
        self.trap_columns_x = []
        self.trap_qpoints = []
        self.path_trap = []
        self.p_start = None
        self.p_finish = None
        self.pick_mode = None
        self._draw_state()

    # ---------- algorithm 1: triangulation ----------
    def run_tri(self):
        if tr is None or nx is None or Polygon is None:
            messagebox.showerror("Dependențe", "Necesare: triangle, shapely, networkx")
            return
        if not (self.p_start and self.p_finish):
            messagebox.showinfo("Info", "Selectează mai întâi START și FINISH.")
            return

        data = self._build_pslg()
        T = tr.triangulate(data, "pDQ")
        if "triangles" not in T:
            messagebox.showerror("Triangulation", "Nu s-au generat triunghiuri.")
            return

        vertices = [tuple(map(float, v)) for v in T["vertices"]]
        tris_idx = [tuple(map(int, tri)) for tri in T["triangles"]]

        self.tri_cells = []
        tri_polys: Dict[int, PolygonType] = {}
        for i, (a, b, c) in enumerate(tris_idx):
            pts = (vertices[a], vertices[b], vertices[c])
            ctd = centroid(pts)
            tri_polys[i] = Polygon(pts)
            minx = min(p[0] for p in pts)
            maxx = max(p[0] for p in pts)
            miny = min(p[1] for p in pts)
            maxy = max(p[1] for p in pts)
            self.tri_cells.append(TriangleCell(i, (a, b, c), pts, ctd, (minx, miny, maxx, maxy)))

        G = nx.Graph()
        for cell in self.tri_cells:
            G.add_node(cell.idx, pos=cell.c)
        edge_to_tri: Dict[Tuple[int, int], int] = {}
        for cell in self.tri_cells:
            a, b, c = cell.verts
            for u, v in [(a, b), (b, c), (c, a)]:
                key = tuple(sorted((u, v)))
                if key in edge_to_tri:
                    j = edge_to_tri[key]
                    d = math.hypot(self.tri_cells[j].c[0] - cell.c[0], self.tri_cells[j].c[1] - cell.c[1])
                    G.add_edge(j, cell.idx, weight=d)
                else:
                    edge_to_tri[key] = cell.idx

        pS = Point(self.p_start)
        pF = Point(self.p_finish)
        tri_s = self._locate_point_triangle(pS, tri_polys)
        tri_f = self._locate_point_triangle(pF, tri_polys)
        if tri_s is None or tri_f is None:
            messagebox.showerror("Puncte", "START/FINISH nu sunt în mesh.")
            return

        start_id, finish_id = -1, -2
        G.add_node(start_id, pos=self.p_start)
        G.add_node(finish_id, pos=self.p_finish)
        G.add_edge(start_id, tri_s, weight=self._dist(self.p_start, self.tri_cells[tri_s].c))
        G.add_edge(finish_id, tri_f, weight=self._dist(self.p_finish, self.tri_cells[tri_f].c))
        node_path = nx.shortest_path(G, start_id, finish_id, weight="weight")

        self.centroid_nodes = {cell.idx: cell.c for cell in self.tri_cells}
        self.path_tri = [n for n in node_path if n >= 0]
        self.path_trap = []  # hide the other overlay
        self._draw_state()

    # ---------- algorithm 2: trapezoidal (Q-midpoint) ----------
    def run_trapezoidal(self):
        if Polygon is None or nx is None:
            messagebox.showerror("Dependențe", "Necesare: shapely, networkx")
            return
        if not (self.p_start and self.p_finish):
            messagebox.showinfo("Info", "Selectează mai întâi START și FINISH.")
            return

        outer_poly = Polygon(self.outer)
        holes = [Polygon(p) for p in self.obstacles]
        free_space = outer_poly.difference(unary_union(holes) if holes else None)

        # columns only from obstacle vertices
        xset = set()
        for poly in self.obstacles:
            for (x, _) in poly:
                xset.add(float(x))
        if not xset:
            messagebox.showwarning("Trapezoidal", "Nu există obstacole — nu am din ce trage coloane.")
            return
        xs = sorted(_dedup_sorted(list(xset), eps=1e-6))

        class Column:
            __slots__ = ("x", "segments", "qpoints", "node_ids")

            def __init__(self, x):
                self.x = x
                self.segments: List[Tuple[float, float]] = []
                self.qpoints: List[Point2D] = []
                self.node_ids: List[int] = []

        columns: List[Column] = []
        ymin = min(p[1] for p in self.outer) - 1.0
        ymax = max(p[1] for p in self.outer) + 1.0

        for x in xs:
            col = Column(x)
            line = LineString([(x, ymin), (x, ymax)])
            inter = free_space.intersection(line)

            def add_seg(y1, y2):
                y_lo, y_hi = (y1, y2) if y1 <= y2 else (y2, y1)
                if y_hi - y_lo <= 1e-6:
                    return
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

            if col.segments:
                columns.append(col)

        if not columns:
            messagebox.showwarning("Trapezoidal", "Nu s-au format segmente vizibile din vârfuri.")
            return

        G = nx.Graph()
        next_id = 0
        for col in columns:
            col.node_ids = []
            for qp in col.qpoints:
                nid = next_id
                next_id += 1
                col.node_ids.append(nid)
                G.add_node(nid, pos=qp)

        def seg_ok(a: Point2D, b: Point2D) -> bool:
            seg = LineString([a, b])
            return free_space.buffer(1e-8).covers(seg)

        for i in range(len(columns) - 1):
            L, R = columns[i], columns[i + 1]
            for nidL in L.node_ids:
                a = G.nodes[nidL]["pos"]
                for nidR in R.node_ids:
                    b = G.nodes[nidR]["pos"]
                    if seg_ok(a, b):
                        G.add_edge(nidL, nidR, weight=math.hypot(a[0] - b[0], a[1] - b[1]))

        # connect start/finish to nearest column (in X) via visible segment
        def nearest_col_idx(x) -> int:
            best, bestdx = 0, 1e18
            for k, col in enumerate(columns):
                dx = abs(col.x - x)
                if dx < bestdx:
                    best, bestdx = k, dx
            return best

        def nearest_q_in_col(pt: Point2D, col: Column) -> Optional[int]:
            if not col.node_ids:
                return None
            nid_best, d_best = None, 1e18
            for nid in col.node_ids:
                q = G.nodes[nid]["pos"]
                d = math.hypot(pt[0] - q[0], pt[1] - q[1])
                if d < d_best:
                    nid_best, d_best = nid, d
            return nid_best

        start_id, finish_id = -1, -2
        G.add_node(start_id, pos=self.p_start)
        G.add_node(finish_id, pos=self.p_finish)

        cs = nearest_col_idx(self.p_start[0])
        ns = nearest_q_in_col(self.p_start, columns[cs])
        cf = nearest_col_idx(self.p_finish[0])
        nf = nearest_q_in_col(self.p_finish, columns[cf])
        if ns is None or nf is None:
            messagebox.showwarning("Trapezoidal", "Conectare S/F imposibilă (nu există Q-uri în coloane).")
            return

        if seg_ok(self.p_start, G.nodes[ns]["pos"]):
            G.add_edge(start_id, ns, weight=self._dist(self.p_start, G.nodes[ns]["pos"]))
        if seg_ok(self.p_finish, G.nodes[nf]["pos"]):
            G.add_edge(finish_id, nf, weight=self._dist(self.p_finish, G.nodes[nf]["pos"]))

        try:
            node_path = nx.shortest_path(G, start_id, finish_id, weight="weight")
        except Exception:
            messagebox.showwarning("Trapezoidal", "Nu s-a găsit un drum între START și FINISH.")
            return

        self.trap_columns_x = [c.x for c in columns]
        self.trap_qpoints = [G.nodes[n]["pos"] for n in G.nodes if isinstance(n, int) and n >= 0]
        self.path_trap = [G.nodes[n]["pos"] for n in node_path]
        self.path_tri = []
        self._draw_state()

    # ---------- save / load CSV ----------
    def save_csv(self):
        path = filedialog.asksaveasfilename(
            title="Salvează hartă",
            defaultextension=".csv",
            filetypes=[("CSV files", "*.csv")],
        )
        if not path:
            return
        try:
            with open(path, "w", newline="") as f:
                w = csv.writer(f)
                w.writerow(["FORMAT", "obstacle_map_v1"])
                w.writerow(["META", f"width_cm={self.width_cm}", f"height_cm={self.height_cm}"])
                if self.p_start:
                    xs, ys = self._px_to_cm(self.p_start)
                    w.writerow(["START", f"{xs:.6f}", f"{ys:.6f}"])
                if self.p_finish:
                    xf, yf = self._px_to_cm(self.p_finish)
                    w.writerow(["FINISH", f"{xf:.6f}", f"{yf:.6f}"])
                for idx, poly in enumerate(self.obstacles):
                    for (x, y) in poly:
                        xc, yc = self._px_to_cm((x, y))
                        w.writerow(["OBSTACLE", idx, f"{xc:.6f}", f"{yc:.6f}"])
                    w.writerow(["OBSTACLE_END", idx])
            messagebox.showinfo("CSV", f"Harta a fost salvată: {os.path.basename(path)}")
        except Exception as e:
            messagebox.showerror("CSV", f"Eroare la salvare:\n{e}")

    def import_csv(self):
        path = filedialog.askopenfilename(
            title="Importă hartă",
            filetypes=[("CSV files", "*.csv"), ("All files", "*.*")],
        )
        if not path:
            return
        try:
            with open(path, "r", newline="") as f:
                r = csv.reader(f)
                version_ok = False
                obstacles_cm: Dict[int, List[Tuple[float, float]]] = {}
                p_start_cm = None
                p_finish_cm = None
                for row in r:
                    if not row:
                        continue
                    tag = row[0].strip().upper()
                    if tag == "FORMAT" and "obstacle_map_v1" in row[1]:
                        version_ok = True
                    elif tag == "META":
                        pass  # available if you want to adapt scale later
                    elif tag == "START":
                        p_start_cm = (float(row[1]), float(row[2]))
                    elif tag == "FINISH":
                        p_finish_cm = (float(row[1]), float(row[2]))
                    elif tag == "OBSTACLE":
                        idx = int(row[1])
                        obstacles_cm.setdefault(idx, []).append((float(row[2]), float(row[3])))
                    elif tag == "OBSTACLE_END":
                        pass
                if not version_ok:
                    raise ValueError("CSV necunoscut (lipsește FORMAT obstacle_map_v1).")

            self.clear_all()
            for k in sorted(obstacles_cm.keys()):
                pts_px = [self._cm_to_px(xc, yc) for (xc, yc) in obstacles_cm[k]]
                if len(pts_px) >= 3:
                    self.obstacles.append(ensure_ccw(pts_px))
            if p_start_cm:
                self.p_start = self._cm_to_px(*p_start_cm)
            if p_finish_cm:
                self.p_finish = self._cm_to_px(*p_finish_cm)

            self._draw_state()
            messagebox.showinfo("CSV", f"Harta a fost importată: {os.path.basename(path)}")
        except Exception as e:
            messagebox.showerror("CSV", f"Eroare la import:\n{e}")

    # ---------- common helpers ----------
    def _build_pslg(self):
        if Polygon is None:
            raise RuntimeError("Shapely lipsă.")
        outer_poly = Polygon(self.outer)
        holes_poly = [Polygon(p) for p in self.obstacles]
        for hp in holes_poly:
            if not hp.within(outer_poly):
                raise ValueError("Obstacol în afara cadrului.")
        verts: List[Point2D] = []
        segs: List[Tuple[int, int]] = []

        def push_ring(ring: List[Point2D]):
            base = len(verts)
            verts.extend(ring)
            for i in range(len(ring)):
                segs.append((base + i, base + (i + 1) % len(ring)))

        push_ring(ensure_ccw(self.outer))
        for poly in self.obstacles:
            push_ring(ensure_ccw(poly))

        holes = []
        for poly in self.obstacles:
            rp = Polygon(poly).representative_point()
            holes.append((float(rp.x), float(rp.y)))
        return {"vertices": verts, "segments": segs, "holes": holes}

    def _point_in_free_space(self, p: Point2D) -> bool:
        if Polygon is None:
            return True
        P = Point(p)
        if not P.within(Polygon(self.outer)):
            return False
        for ob in self.obstacles:
            if P.within(Polygon(ob)):
                return False
        return True

    @staticmethod
    def _dist(a: Point2D, b: Point2D) -> float:
        return math.hypot(a[0] - b[0], a[1] - b[1])

    @staticmethod
    def _locate_point_triangle(pt: PointType, tri_polys: Dict[int, PolygonType]) -> Optional[int]:
        for idx, poly in tri_polys.items():
            if poly.contains(pt) or poly.touches(pt):
                return idx
        return None


if __name__ == "__main__":
    app = ToolApp()
    app.mainloop()
