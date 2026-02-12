# wind_width_gui.py
# Fut: python wind_width_gui.py
#
# Tkinter GUI a 2. feladatra:
# - térkép txt kiválasztása
# - greedy út generálása (idő <= 43200)
# - kiírja a betűsort (N/S/E/W), time, width
# - mentés gomb

from __future__ import annotations
import heapq
import tkinter as tk
from tkinter import ttk, filedialog, messagebox
from dataclasses import dataclass
from typing import List, Tuple, Optional, Iterable, Set

Pos = Tuple[int, int]
TIME_LIMIT = 43200

VIS_PATTERN = [
    "...........",
    "....***....",
    "..*******..",
    "..*******..",
    ".*********.",
    ".****H****.",
    ".*********.",
    "..*******..",
    "..*******..",
    "....***....",
    "...........",
]

def build_vis_offsets(pattern: List[str]) -> List[Tuple[int, int]]:
    cx = len(pattern) // 2
    cy = len(pattern[0]) // 2
    off = []
    for i, row in enumerate(pattern):
        for j, ch in enumerate(row):
            if ch == "*":
                off.append((i - cx, j - cy))
    return off

VIS_OFFSETS = build_vis_offsets(VIS_PATTERN)

@dataclass
class Grid:
    g: List[List[str]]
    h: int
    w: int
    pad: str = "~"

    @staticmethod
    def read_from_file(path: str, pad: str = "~") -> "Grid":
        with open(path, "r", encoding="utf-8") as f:
            lines = [ln.rstrip("\n") for ln in f.readlines()]
        raw = [list(ln) for ln in lines]
        h = len(raw)
        w = max((len(r) for r in raw), default=0)
        g = []
        for r in raw:
            if len(r) < w:
                r = r + [pad] * (w - len(r))
            g.append(r)
        return Grid(g=g, h=h, w=w, pad=pad)

    def get(self, x: int, y: int) -> str:
        return self.g[x][y]

    def find_char(self, ch: str) -> Optional[Pos]:
        for i in range(self.h):
            for j in range(self.w):
                if self.g[i][j] == ch:
                    return (i, j)
        return None

def is_land(ch: str) -> bool:
    return ch.isdigit()  # '1'..'9'

def passable(ch: str) -> bool:
    # nem léphetünk szárazföldre
    return not is_land(ch)

def build_calm_mask(grid: Grid) -> List[List[bool]]:
    calm = [[False] * grid.w for _ in range(grid.h)]
    for x in range(grid.h):
        for y in range(grid.w):
            ch = grid.get(x, y)
            if ch.isdigit():
                k = int(ch)
                for d in range(1, k + 1):
                    yy = y - d
                    if yy < 0:
                        break
                    calm[x][yy] = True
    return calm

def move_cost(calm: List[List[bool]], x: int, y: int, dirch: str) -> int:
    # Költség az INDULÓ cellától
    if calm[x][y]:
        return 50
    if dirch in ("N", "S"):
        return 55
    if dirch == "E":
        return 70
    if dirch == "W":
        return 35
    raise ValueError("Invalid direction")

def neighbors4(grid: Grid, x: int, y: int) -> Iterable[Tuple[int, int, str]]:
    if x - 1 >= 0:       yield (x - 1, y, "N")
    if x + 1 < grid.h:   yield (x + 1, y, "S")
    if y - 1 >= 0:       yield (x, y - 1, "W")
    if y + 1 < grid.w:   yield (x, y + 1, "E")

def dijkstra_to_goal_reverse(grid: Grid, goal: Pos, calm: List[List[bool]]) -> List[List[int]]:
    INF = 10**18
    dist = [[INF] * grid.w for _ in range(grid.h)]
    gx, gy = goal
    dist[gx][gy] = 0
    pq = [(0, gx, gy)]
    while pq:
        d, ux, uy = heapq.heappop(pq)
        if d != dist[ux][uy]:
            continue

        # p = (ux+1,uy) -> u, irány N
        px = ux + 1
        if px < grid.h and passable(grid.get(px, uy)):
            c = move_cost(calm, px, uy, "N")
            nd = d + c
            if nd < dist[px][uy]:
                dist[px][uy] = nd
                heapq.heappush(pq, (nd, px, uy))

        # p = (ux-1,uy) -> u, irány S
        px = ux - 1
        if px >= 0 and passable(grid.get(px, uy)):
            c = move_cost(calm, px, uy, "S")
            nd = d + c
            if nd < dist[px][uy]:
                dist[px][uy] = nd
                heapq.heappush(pq, (nd, px, uy))

        # p = (ux,uy+1) -> u, irány W
        py = uy + 1
        if py < grid.w and passable(grid.get(ux, py)):
            c = move_cost(calm, ux, py, "W")
            nd = d + c
            if nd < dist[ux][py]:
                dist[ux][py] = nd
                heapq.heappush(pq, (nd, ux, py))

        # p = (ux,uy-1) -> u, irány E
        py = uy - 1
        if py >= 0 and passable(grid.get(ux, py)):
            c = move_cost(calm, ux, py, "E")
            nd = d + c
            if nd < dist[ux][py]:
                dist[ux][py] = nd
                heapq.heappush(pq, (nd, ux, py))

    return dist

def visible_gain(grid: Grid, x: int, y: int, seen: Set[int]) -> int:
    gain = 0
    w = grid.w
    for dx, dy in VIS_OFFSETS:
        xx, yy = x + dx, y + dy
        if 0 <= xx < grid.h and 0 <= yy < grid.w:
            if is_land(grid.get(xx, yy)):
                cid = xx * w + yy
                if cid not in seen:
                    gain += 1
    return gain

def apply_visible(grid: Grid, x: int, y: int, seen: Set[int]) -> int:
    gain = 0
    w = grid.w
    for dx, dy in VIS_OFFSETS:
        xx, yy = x + dx, y + dy
        if 0 <= xx < grid.h and 0 <= yy < grid.w:
            if is_land(grid.get(xx, yy)):
                cid = xx * w + yy
                if cid not in seen:
                    seen.add(cid)
                    gain += 1
    return gain

def greedy_build_path(grid: Grid, start: Pos, goal: Pos, calm: List[List[bool]], dist_to_goal: List[List[int]]) -> Tuple[str, int, int]:
    INF = 10**18
    sx, sy = start
    gx, gy = goal
    if dist_to_goal[sx][sy] >= INF:
        raise RuntimeError("Nincs út H-ból X-be (nem lépünk szárazföldre).")

    x, y = sx, sy
    t = 0
    path: List[str] = []
    seen: Set[int] = set()
    apply_visible(grid, x, y, seen)

    step_cap = grid.h * grid.w * 30
    for _ in range(step_cap):
        if (x, y) == (gx, gy):
            return ("".join(path), t, len(seen))

        best = None  # (score, gain, -dtg, dirch, nx, ny, c)

        for nx, ny, dirch in neighbors4(grid, x, y):
            if not passable(grid.get(nx, ny)):
                continue
            c = move_cost(calm, x, y, dirch)
            dtg = dist_to_goal[nx][ny]
            if dtg >= INF:
                continue
            if t + c + dtg > TIME_LIMIT:
                continue

            gain = visible_gain(grid, nx, ny, seen)
            score = gain / c if c > 0 else 1e18
            cand = (score, gain, -dtg, dirch, nx, ny, c)
            if best is None or cand > best:
                best = cand

        if best is None:
            # fallback: menj a cél felé biztosan
            best2 = None  # (- (c+dtg), dirch, nx, ny, c)
            for nx, ny, dirch in neighbors4(grid, x, y):
                if not passable(grid.get(nx, ny)):
                    continue
                c = move_cost(calm, x, y, dirch)
                dtg = dist_to_goal[nx][ny]
                if dtg >= INF:
                    continue
                if t + c + dtg > TIME_LIMIT:
                    continue
                cand2 = (-(c + dtg), dirch, nx, ny, c)
                if best2 is None or cand2 > best2:
                    best2 = cand2
            if best2 is None:
                raise RuntimeError("Beragadtam: nincs lépés, amivel időben célba érnék.")
            _, dirch, nx, ny, c = best2
        else:
            _, _, _, dirch, nx, ny, c = best

        path.append(dirch)
        t += c
        x, y = nx, ny
        apply_visible(grid, x, y, seen)

    raise RuntimeError("Step cap elérve (valószínű túl sok körözés).")


# ----------------------------
# Tkinter GUI
# ----------------------------

class App(tk.Tk):
    def __init__(self):
        super().__init__()
        self.title("Szél + szélesség útvonal (H→X)")
        self.geometry("1000x720")

        self.path_var = tk.StringVar(value="")
        self.out_var = tk.StringVar(value="solution.txt")

        self._last_route = ""

        self._build()

    def _build(self):
        top = ttk.Frame(self, padding=10)
        top.pack(fill="x")

        ttk.Label(top, text="Térkép file (.txt):").grid(row=0, column=0, sticky="w")
        ttk.Entry(top, textvariable=self.path_var, width=80).grid(row=0, column=1, sticky="we", padx=6)
        ttk.Button(top, text="Browse…", command=self.browse).grid(row=0, column=2, sticky="e")

        ttk.Label(top, text="Kimenet fájl:").grid(row=1, column=0, sticky="w", pady=(8, 0))
        ttk.Entry(top, textvariable=self.out_var, width=30).grid(row=1, column=1, sticky="w", pady=(8, 0), padx=6)
        ttk.Button(top, text="Save route", command=self.save_route).grid(row=1, column=2, sticky="e", pady=(8, 0))

        btns = ttk.Frame(self, padding=10)
        btns.pack(fill="x")
        ttk.Button(btns, text="Run (generate route)", command=self.run_solver).pack(side="left")
        ttk.Button(btns, text="Copy route to clipboard", command=self.copy_route).pack(side="left", padx=10)
        ttk.Button(btns, text="Clear", command=self.clear).pack(side="left")

        info = ttk.LabelFrame(self, text="Eredmény", padding=10)
        info.pack(fill="x", padx=10, pady=8)

        self.stat_lbl = ttk.Label(info, text="(még nincs futtatva)", justify="left")
        self.stat_lbl.pack(anchor="w")

        out = ttk.LabelFrame(self, text="Útvonal (N/S/E/W)", padding=10)
        out.pack(fill="both", expand=True, padx=10, pady=(0, 10))

        self.route_txt = tk.Text(out, wrap="word", height=18)
        self.route_txt.pack(fill="both", expand=True)

    def browse(self):
        p = filedialog.askopenfilename(
            title="Válaszd ki az archipelago.txt-t",
            filetypes=[("Text files", "*.txt"), ("All files", "*.*")]
        )
        if p:
            self.path_var.set(p)

    def clear(self):
        self.route_txt.delete("1.0", "end")
        self.stat_lbl.config(text="(még nincs futtatva)")
        self._last_route = ""

    def run_solver(self):
        path = self.path_var.get().strip()
        if not path:
            messagebox.showerror("Hiányzik a file", "Válaszd ki a térkép txt-t.")
            return

        try:
            grid = Grid.read_from_file(path, pad="~")
            start = grid.find_char("H")
            goal = grid.find_char("X")
            if start is None or goal is None:
                raise RuntimeError("A térképen kell lennie 'H' és 'X' karakternek.")

            calm = build_calm_mask(grid)
            dist_to_goal = dijkstra_to_goal_reverse(grid, goal, calm)

            route, time_spent, width = greedy_build_path(grid, start, goal, calm, dist_to_goal)

            if time_spent > TIME_LIMIT:
                raise RuntimeError(f"Időlimit túllépés: {time_spent} > {TIME_LIMIT}")

            self._last_route = route
            self.route_txt.delete("1.0", "end")
            self.route_txt.insert("1.0", route)

            self.stat_lbl.config(
                text=f"Lépések: {len(route)}\nIdő: {time_spent} mp (limit {TIME_LIMIT})\nSzélesség: {width} (különböző land cellák látva)"
            )
        except Exception as e:
            messagebox.showerror("Hiba", str(e))

    def copy_route(self):
        if not self._last_route:
            messagebox.showinfo("Nincs útvonal", "Előbb nyomj egy Run-t.")
            return
        self.clipboard_clear()
        self.clipboard_append(self._last_route)
        messagebox.showinfo("Másolva", "Útvonal a vágólapra másolva.")

    def save_route(self):
        if not self._last_route:
            messagebox.showinfo("Nincs útvonal", "Előbb nyomj egy Run-t.")
            return
        outp = self.out_var.get().strip() or "solution.txt"
        try:
            with open(outp, "w", encoding="utf-8") as f:
                f.write(self._last_route + "\n")
            messagebox.showinfo("Mentve", f"Elmentve ide: {outp}")
        except Exception as e:
            messagebox.showerror("Mentési hiba", str(e))


if __name__ == "__main__":
    App().mainloop()
