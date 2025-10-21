from __future__ import annotations
import csv
from typing import List, Tuple, Optional

from helpers import Point2D

# CSV layout (all in cm):
# FORMAT, obstacle_map_v1
# META, width_cm=..., height_cm=...
# START, x_cm, y_cm
# FINISH, x_cm, y_cm
# OBSTACLE, id, x_cm, y_cm
# OBSTACLE_END, id

def save_map_csv(path: str, width_cm: float, height_cm: float,
                 p_start_px: Optional[Point2D], p_finish_px: Optional[Point2D],
                 obstacles_px: List[List[Point2D]],
                 px_to_cm):
    with open(path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["FORMAT", "obstacle_map_v1"])
        w.writerow(["META", f"width_cm={width_cm}", f"height_cm={height_cm}"])
        if p_start_px:
            xs, ys = px_to_cm(p_start_px); w.writerow(["START", f"{xs:.6f}", f"{ys:.6f}"])
        if p_finish_px:
            xf, yf = px_to_cm(p_finish_px); w.writerow(["FINISH", f"{xf:.6f}", f"{yf:.6f}"])
        for idx, poly in enumerate(obstacles_px):
            for (x, y) in poly:
                xc, yc = px_to_cm((x, y))
                w.writerow(["OBSTACLE", idx, f"{xc:.6f}", f"{yc:.6f}"])
            w.writerow(["OBSTACLE_END", idx])

def load_map_csv(path: str):
    p_start_cm = None
    p_finish_cm = None
    obstacles: List[List[Tuple[float, float]]] = []
    temp: dict[int, List[Tuple[float, float]]] = {}
    with open(path, "r", newline="") as f:
        r = csv.reader(f)
        version_ok = False
        for row in r:
            if not row: continue
            tag = row[0].strip().upper()
            if tag == "FORMAT" and "obstacle_map_v1" in row[1]:
                version_ok = True
            elif tag == "START":
                p_start_cm = (float(row[1]), float(row[2]))
            elif tag == "FINISH":
                p_finish_cm = (float(row[1]), float(row[2]))
            elif tag == "OBSTACLE":
                idx = int(row[1])
                temp.setdefault(idx, []).append((float(row[2]), float(row[3])))
            elif tag == "OBSTACLE_END":
                pass
        if not version_ok:
            raise ValueError("Unknown CSV format.")
    for k in sorted(temp.keys()):
        obstacles.append(temp[k])
    return p_start_cm, p_finish_cm, obstacles
