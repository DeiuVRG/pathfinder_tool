from __future__ import annotations

import tkinter as tk
from tkinter import ttk, messagebox, filedialog
from typing import List, Tuple, Optional, Dict

from ui_style import apply_style
from helpers import Point2D, ensure_ccw, _dedup_sorted
from geometry_utils import point_in_free_space, build_pslg
from io_csv import save_map_csv, load_map_csv
from algorithms.triangulation import triangulation_path, TriangleCell
from algorithms.trapezoidal import trapezoidal_path

# -------------------------------------------------------------------
# Main UI application (draw, interactions, run algorithms)
# -------------------------------------------------------------------

class ToolApp(tk.Tk):
    def __init__(self, W=1100, H=700, pad=40):
        super().__init__()
        self.title("2D Obstacle Mapper - Triangulation & Trapezoidal")
        self.geometry(f"{W}x{H+80}")
        self.minsize(900, 560)
        self.configure(bg="#0b1220")
        self.resizable(True, True)

        # ttk style (dark, high contrast)
        self.style = ttk.Style(self)
        apply_style(self.style)

        # Canvas
        self.W, self.H, self.pad = W, H, pad
        self.canvas = tk.Canvas(self, bg="#0d1b1e", width=W, height=H, highlightthickness=0)
        self.canvas.pack(side=tk.TOP, fill=tk.BOTH, expand=True)

        # Mouse coordinates (top-right overlay)
        self.coord_var = tk.StringVar(value="(-- cm, -- cm)")
        self.coord_lbl = ttk.Label(
            self.canvas,
            textvariable=self.coord_var,
            foreground="#e5e7eb",
            background="#0d1b1e",
            font=("Consolas", 10),
        )
        self.coord_lbl.place(relx=1.0, x=-10, y=10, anchor="ne")

        # Controls bar
        bar = ttk.Frame(self, padding=(8, 6)); bar.pack(side=tk.BOTTOM, fill=tk.X)
        left = ttk.Frame(bar); left.pack(side=tk.LEFT)
        right = ttk.Frame(bar); right.pack(side=tk.RIGHT)

        ttk.Button(left, text="Obstacol nou", command=self.start_obstacle).pack(side=tk.LEFT, padx=4)
        ttk.Button(left, text="Inchide obstacol", command=self.close_obstacle).pack(side=tk.LEFT, padx=4)
        ttk.Button(left, text="Undo punct", command=self.undo_point).pack(side=tk.LEFT, padx=4)
        ttk.Button(left, text="Alege START", command=lambda: self.set_pick_mode("start")).pack(side=tk.LEFT, padx=8)
        ttk.Button(left, text="Alege FINISH", command=lambda: self.set_pick_mode("finish")).pack(side=tk.LEFT, padx=4)
        ttk.Button(left, text="Reset puncte", command=self.reset_sf).pack(side=tk.LEFT, padx=8)

        ttk.Button(right, text="Importa harta (CSV)", command=self.import_csv).pack(side=tk.LEFT, padx=6)
        ttk.Button(right, text="Salveaza harta (CSV)", command=self.save_csv, style="Accent.TButton").pack(side=tk.LEFT, padx=6)
        self.btn_run_trap = ttk.Button(right, text="Trapezoidal (Q-midpoint)", command=self.run_trapezoidal,
                                       state=tk.DISABLED, style="Accent.TButton")
        self.btn_run_trap.pack(side=tk.LEFT, padx=6)
        self.btn_run_tri = ttk.Button(right, text="Triangulare (centroizi)", command=self.run_tri,
                                      state=tk.DISABLED, style="Accent.TButton")
        self.btn_run_tri.pack(side=tk.LEFT, padx=6)
        ttk.Button(right, text="Clear", command=self.clear_all).pack(side=tk.LEFT, padx=6)

        # Workspace outline (a pentagon-like shape)
        self.outer = ensure_ccw([
            (pad, H - pad), (W * 0.06, pad * 2), (W * 0.5, pad),
            (W - pad, H * 0.2), (W - pad * 1.5, H - pad * 0.8)
        ])

        # Physical scale (cm)
        self.width_cm = 200.0
        self.height_cm = 120.0
        self.scale_x = self.W / self.width_cm
        self.scale_y = self.H / self.height_cm

        # Scene state
        self.current: List[Point2D] = []
        self.obstacles: List[List[Point2D]] = []

        # Start/Finish
        self.pick_mode: Optional[str] = None
        self.p_start: Optional[Point2D] = None
        self.p_finish: Optional[Point2D] = None

        # Triangulation overlays
        self.tri_cells: List[TriangleCell] = []
        self.centroid_nodes: Dict[int, Point2D] = {}
        self.path_tri: List[int] = []

        # Trapezoidal overlays
        self.trap_columns_x: List[float] = []
        self.trap_qpoints: List[Point2D] = []
        self.path_trap: List[Point2D] = []

        # Events
        self.drawing_enabled = False
        self.canvas.bind("<Button-1>", self.on_left_click)
        self.canvas.bind("<Double-Button-1>", lambda e: self.close_obstacle())
        self.canvas.bind("<Motion>", self.on_mouse_move)
        self.canvas.bind("<Configure>", self.on_resize)

        self._draw_state()

    # ---------------- basic drawing ----------------

    def _draw_state(self):
        self.canvas.delete("all")
        self._draw_axes()
        self._draw_polygon(self.outer, outline="#2dd4bf", width=3, fill="")
        for poly in self.obstacles:
            self._draw_polygon(poly, outline="#f59e0b", width=2, fill="#0ea5b8")

        if self.current:
            self._draw_polyline(self.current, "#fde047", 2)
            for p in self.current: self._dot(p, "#fde047")

        if self.p_start:
            self._dot(self.p_start, "#22c55e", r=6)
            xs, ys = self._px_to_cm(self.p_start)
            self.canvas.create_text(self.p_start[0] + 10, self.p_start[1],
                                    text=f"START ({xs:.1f}cm,{ys:.1f}cm)", fill="#cbd5e1",
                                    anchor="w", font=("Consolas", 10))
        if self.p_finish:
            self._dot(self.p_finish, "#ef4444", r=6)
            xf, yf = self._px_to_cm(self.p_finish)
            self.canvas.create_text(self.p_finish[0] + 10, self.p_finish[1],
                                    text=f"FINISH ({xf:.1f}cm,{yf:.1f}cm)", fill="#cbd5e1",
                                    anchor="w", font=("Consolas", 10))

        # triangulation overlay
        if self.path_tri:
            for cell in self.tri_cells:
                self._draw_polygon([*cell.pts], outline="#8b5cf6", width=1, dash=(2, 2), fill="")
            for c in self.centroid_nodes.values(): self._dot(c, "#93c5fd", r=3)
            polyline = [self.centroid_nodes[i] for i in self.path_tri]
            if self.p_start: polyline.insert(0, self.p_start)
            if self.p_finish: polyline.append(self.p_finish)
            self._draw_polyline(polyline, "#22c55e", 4)

        # trapezoidal overlay
        if self.path_trap:
            for x in self.trap_columns_x:
                self.canvas.create_line(x, self.pad / 2, x, self.H - self.pad / 2, fill="#64748b", dash=(2, 4))
            for q in self.trap_qpoints: self._dot(q, "#fde68a", r=4)
            self._draw_polyline(self.path_trap, "#38bdf8", 4)

        enabled = self.p_start is not None and self.p_finish is not None
        self.btn_run_tri.config(state=(tk.NORMAL if enabled else tk.DISABLED))
        self.btn_run_trap.config(state=(tk.NORMAL if enabled else tk.DISABLED))

        self.coord_lbl.lift()
        self.coord_lbl.place(relx=1.0, x=-10, y=10, anchor="ne")

    def _draw_axes(self):
        # axes with ticks (cm), origin bottom-left
        self.canvas.create_line(0, self.H - 1, self.W, self.H - 1, fill="#475569", width=2)  # OX
        self.canvas.create_line(1, 0, 1, self.H, fill="#475569", width=2)                    # OY
        step_cm = 10.0
        for i in range(int(self.width_cm // step_cm) + 1):
            x = i * step_cm * self.scale_x
            self.canvas.create_line(x, self.H - 6, x, self.H, fill="#475569")
            self.canvas.create_text(x + 2, self.H - 18, text=f"{int(i*step_cm)}",
                                    anchor="nw", fill="#94a3b8", font=("Consolas", 9))
        for j in range(int(self.height_cm // step_cm) + 1):
            y = self.H - j * step_cm * self.scale_y
            self.canvas.create_line(0, y, 6, y, fill="#475569")
            self.canvas.create_text(8, y - 2, text=f"{int(j*step_cm)}",
                                    anchor="sw", fill="#94a3b8", font=("Consolas", 9))
        self.canvas.create_text(8, 14, text="OY (cm)", fill="#94a3b8", anchor="nw", font=("Consolas", 9))
        self.canvas.create_text(self.W - 60, self.H - 20, text="OX (cm)", fill="#94a3b8", anchor="nw", font=("Consolas", 9))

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

    # ---------------- transforms ----------------

    def _cm_to_px(self, x_cm: float, y_cm: float) -> Point2D:
        return x_cm * self.scale_x, self.H - y_cm * self.scale_y

    def _px_to_cm(self, p: Point2D) -> Tuple[float, float]:
        return p[0] / self.scale_x, (self.H - p[1]) / self.scale_y

    # ---------------- events ----------------

    def on_mouse_move(self, event):
        x_cm = event.x / self.scale_x
        y_cm = (self.H - event.y) / self.scale_y
        self.coord_var.set(f"({x_cm:.1f} cm, {y_cm:.1f} cm)")

    def on_resize(self, event):
        if event.width <= 1 or event.height <= 1: return
        oldW, oldH = self.W, self.H
        if event.width == oldW and event.height == oldH: return
        sx, sy = event.width / oldW, event.height / oldH
        self.W, self.H = event.width, event.height
        self.scale_x = self.W / self.width_cm
        self.scale_y = self.H / self.height_cm

        def scale_pts(pts: List[Point2D]) -> List[Point2D]:
            return [(p[0] * sx, p[1] * sy) for p in pts]

        self.outer = scale_pts(self.outer)
        self.current = scale_pts(self.current)
        self.obstacles = [scale_pts(poly) for poly in self.obstacles]
        if self.p_start: self.p_start = (self.p_start[0] * sx, self.p_start[1] * sy)
        if self.p_finish: self.p_finish = (self.p_finish[0] * sx, self.p_finish[1] * sy)

        # invalidate overlays (recomputed on run)
        self.tri_cells = []; self.centroid_nodes = {}; self.path_tri = []
        self.trap_columns_x = []; self.trap_qpoints = []; self.path_trap = []
        self._draw_state()

    # ---------------- interactions ----------------

    def start_obstacle(self):
        if self.current:
            messagebox.showinfo("Info", "Inchide obstacolul curent inainte de a incepe altul.")
            return
        self.drawing_enabled = True
        self.pick_mode = None
        self.current = []
        self._draw_state()

    def set_pick_mode(self, mode: str):
        if self.current:
            messagebox.showinfo("Info", "Inchide obstacolul curent inainte de a alege Start/Finish.")
            return
        self.pick_mode = mode
        self.drawing_enabled = False

    def on_left_click(self, event):
        p = (event.x, event.y)
        if self.drawing_enabled:
            self.current.append(p); self._draw_state(); return
        if self.pick_mode in ("start", "finish"):
            if not point_in_free_space(p, self.outer, self.obstacles):
                messagebox.showerror("Punct invalid", "Alege un punct in spatiul liber.")
                return
            if self.pick_mode == "start": self.p_start = p
            else: self.p_finish = p
            self.pick_mode = None; self._draw_state()

    def undo_point(self):
        if self.current: self.current.pop(); self._draw_state()

    def close_obstacle(self):
        if not self.drawing_enabled: return
        if len(self.current) < 3:
            messagebox.showwarning("Atentie", "Minim 3 puncte pentru un obstacol."); return
        poly = ensure_ccw(self.current)
        # basic validity is checked by shapely in algorithms; keep it simple here
        self.obstacles.append(poly)
        self.current = []; self.drawing_enabled = False; self._draw_state()

    def reset_sf(self):
        self.p_start = None; self.p_finish = None
        self.path_tri = []; self.path_trap = []
        self._draw_state()

    def clear_all(self):
        self.current = []; self.obstacles = []
        self.tri_cells = []; self.centroid_nodes = {}; self.path_tri = []
        self.trap_columns_x = []; self.trap_qpoints = []; self.path_trap = []
        self.p_start = None; self.p_finish = None; self.pick_mode = None
        self._draw_state()

    # ---------------- run algorithms ----------------

    def run_tri(self):
        if not (self.p_start and self.p_finish):
            messagebox.showinfo("Info", "Selecteaza mai intai START si FINISH."); return
        try:
            data = build_pslg(self.outer, self.obstacles)
            tri_cells, centroids, path_nodes = triangulation_path(
                data, self.p_start, self.p_finish
            )
        except Exception as e:
            messagebox.showerror("Triangulation", str(e)); return
        self.tri_cells = tri_cells
        self.centroid_nodes = centroids
        self.path_tri = path_nodes
        self.path_trap = []  # hide trapezoidal overlay
        self._draw_state()

    def run_trapezoidal(self):
        if not (self.p_start and self.p_finish):
            messagebox.showinfo("Info", "Selecteaza mai intai START si FINISH."); return
        try:
            cols_x, qpoints, polyline = trapezoidal_path(
                self.outer, self.obstacles, self.p_start, self.p_finish
            )
        except Exception as e:
            messagebox.showerror("Trapezoidal", str(e)); return
        self.trap_columns_x = cols_x
        self.trap_qpoints = qpoints
        self.path_trap = polyline
        self.path_tri = []   # hide triangulation overlay
        self._draw_state()

    # ---------------- CSV ----------------

    def save_csv(self):
        path = filedialog.asksaveasfilename(
            title="Salveaza harta", defaultextension=".csv",
            filetypes=[("CSV files", "*.csv")]
        )
        if not path: return
        try:
            save_map_csv(path, self.width_cm, self.height_cm,
                         self.p_start, self.p_finish, self.obstacles,
                         px_to_cm=self._px_to_cm)
        except Exception as e:
            messagebox.showerror("CSV", f"Eroare la salvare: {e}")
        else:
            messagebox.showinfo("CSV", "Harta a fost salvata.")

    def import_csv(self):
        path = filedialog.askopenfilename(
            title="Importa harta", filetypes=[("CSV files", "*.csv"), ("All files", "*.*")]
        )
        if not path: return
        try:
            p_start_cm, p_finish_cm, obstacles_cm = load_map_csv(path)
        except Exception as e:
            messagebox.showerror("CSV", f"Eroare la import: {e}")
            return

        # rebuild scene
        self.clear_all()
        self.obstacles = []
        for pts_cm in obstacles_cm:
            pts_px = [self._cm_to_px(xc, yc) for (xc, yc) in pts_cm]
            if len(pts_px) >= 3:
                self.obstacles.append(ensure_ccw(pts_px))
        if p_start_cm: self.p_start = self._cm_to_px(*p_start_cm)
        if p_finish_cm: self.p_finish = self._cm_to_px(*p_finish_cm)
        self._draw_state()


if __name__ == "__main__":
    app = ToolApp()
    app.mainloop()
