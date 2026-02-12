
# grid_gui_lab_with_wind_mode.py
# Fut: python grid_gui_lab_with_wind_mode.py
#
# ÚJ: Radiobutton "VERSENY: Szél feladat (H → X, csak Észak+Kelet)"
# - A szélcsendes zónát a digit-szabály alapján építi (1..9 -> balra k cella calm)
# - Lépésköltség az INDULÓ cellától függ:
#     calm: minden irány 50 (itt csak N/E)
#     szeles: N=55, E=70
# - Dijkstra csak N/E irányokkal

from __future__ import annotations
from dataclasses import dataclass
from collections import deque
import heapq
import tkinter as tk
from tkinter import ttk, filedialog, messagebox
from typing import Callable, Iterable, List, Tuple, Optional, Set, Dict

Pos = Tuple[int, int]


# ----------------------------
# Grid + algoritmusok
# ----------------------------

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

    def find_char(self, ch: str) -> List[Pos]:
        out = []
        for i in range(self.h):
            for j in range(self.w):
                if self.g[i][j] == ch:
                    out.append((i, j))
        return out

    def neighbors(self, x: int, y: int, diag: bool) -> Iterable[Pos]:
        if not diag:
            if x + 1 < self.h: yield (x + 1, y)
            if x - 1 >= 0:     yield (x - 1, y)
            if y + 1 < self.w: yield (x, y + 1)
            if y - 1 >= 0:     yield (x, y - 1)
        else:
            for dx in (-1, 0, 1):
                nx = x + dx
                if not (0 <= nx < self.h):
                    continue
                for dy in (-1, 0, 1):
                    if dx == 0 and dy == 0:
                        continue
                    ny = y + dy
                    if 0 <= ny < self.w:
                        yield (nx, ny)


def connected_components(grid: Grid, is_land: Callable[[str], bool], diag: bool):
    comp_id = [[-1] * grid.w for _ in range(grid.h)]
    comps: List[List[Pos]] = []
    cid = 0
    for i in range(grid.h):
        for j in range(grid.w):
            if comp_id[i][j] != -1:
                continue
            if not is_land(grid.get(i, j)):
                continue
            q = deque([(i, j)])
            comp_id[i][j] = cid
            cells: List[Pos] = []
            while q:
                x, y = q.popleft()
                cells.append((x, y))
                for nx, ny in grid.neighbors(x, y, diag):
                    if comp_id[nx][ny] == -1 and is_land(grid.get(nx, ny)):
                        comp_id[nx][ny] = cid
                        q.append((nx, ny))
            comps.append(cells)
            cid += 1
    return cid, comps, comp_id


def bfs(grid: Grid, start: Pos, passable: Callable[[str], bool], diag: bool):
    dist = [[-1] * grid.w for _ in range(grid.h)]
    parent: List[List[Optional[Pos]]] = [[None] * grid.w for _ in range(grid.h)]
    sx, sy = start
    dist[sx][sy] = 0
    q = deque([(sx, sy)])
    while q:
        x, y = q.popleft()
        for nx, ny in grid.neighbors(x, y, diag):
            if dist[nx][ny] != -1:
                continue
            if not passable(grid.get(nx, ny)):
                continue
            dist[nx][ny] = dist[x][y] + 1
            parent[nx][ny] = (x, y)
            q.append((nx, ny))
    return dist, parent


def reconstruct(parent, start: Pos, goal: Pos) -> Optional[List[Pos]]:
    if start == goal:
        return [start]
    gx, gy = goal
    if parent[gx][gy] is None:
        return None
    path = []
    cur = goal
    while cur != start:
        path.append(cur)
        x, y = cur
        p = parent[x][y]
        if p is None:
            return None
        cur = p
    path.append(start)
    path.reverse()
    return path


def bfs01(grid: Grid, start: Pos, cost01: Callable[[str], Optional[int]], diag: bool):
    INF = 10**18
    dist = [[INF] * grid.w for _ in range(grid.h)]
    sx, sy = start
    dist[sx][sy] = 0
    dq = deque([(sx, sy)])
    while dq:
        x, y = dq.popleft()
        for nx, ny in grid.neighbors(x, y, diag):
            c = cost01(grid.get(nx, ny))
            if c is None:
                continue
            nd = dist[x][y] + c
            if nd < dist[nx][ny]:
                dist[nx][ny] = nd
                if c == 0:
                    dq.appendleft((nx, ny))
                else:
                    dq.append((nx, ny))
    return [[-1 if dist[i][j] == INF else dist[i][j] for j in range(grid.w)] for i in range(grid.h)]


def dijkstra(grid: Grid, start: Pos, cost: Callable[[str], Optional[int]], diag: bool):
    INF = 10**18
    dist = [[INF] * grid.w for _ in range(grid.h)]
    sx, sy = start
    dist[sx][sy] = 0
    pq = [(0, sx, sy)]
    while pq:
        d, x, y = heapq.heappop(pq)
        if d != dist[x][y]:
            continue
        for nx, ny in grid.neighbors(x, y, diag):
            c = cost(grid.get(nx, ny))
            if c is None:
                continue
            nd = d + c
            if nd < dist[nx][ny]:
                dist[nx][ny] = nd
                heapq.heappush(pq, (nd, nx, ny))
    return [[-1 if dist[i][j] == INF else dist[i][j] for j in range(grid.w)] for i in range(grid.h)]


def island_graph_water_reach(grid: Grid, islands: List[List[Pos]], island_id, is_water: Callable[[str], bool], K: int, diag: bool):
    n = len(islands)
    adj: List[Set[int]] = [set() for _ in range(n)]
    for iid in range(n):
        dist = [[-1] * grid.w for _ in range(grid.h)]
        q = deque()
        for x, y in islands[iid]:
            dist[x][y] = 0
            q.append((x, y, 0))
        while q:
            x, y, d = q.popleft()
            for nx, ny in grid.neighbors(x, y, diag):
                if dist[nx][ny] != -1:
                    continue
                ch = grid.get(nx, ny)
                if is_water(ch):
                    if d + 1 <= K:
                        dist[nx][ny] = d + 1
                        q.append((nx, ny, d + 1))
                else:
                    other = island_id[nx][ny]
                    if other != -1 and other != iid:
                        adj[iid].add(other)
                    dist[nx][ny] = d
    for i in range(n):
        for j in list(adj[i]):
            adj[j].add(i)
    return adj


def graph_components(adj: List[Set[int]]):
    n = len(adj)
    seen = [False] * n
    comps = []
    for i in range(n):
        if seen[i]:
            continue
        stack = [i]
        seen[i] = True
        comp = []
        while stack:
            u = stack.pop()
            comp.append(u)
            for v in adj[u]:
                if not seen[v]:
                    seen[v] = True
                    stack.append(v)
        comps.append(comp)
    return comps


# ----------------------------
# Verseny: Szél feladat helper
# ----------------------------

def build_calm_mask(grid: Grid) -> List[List[bool]]:
    """
    calm[x][y] True, ha a cella szélcsendes a digit-szabály alapján.
    Szabály: ha egy cellában '1'..'9' van, akkor tőle BALRA k cella szélcsendes.
    (A digit cella maga nem lesz automatikusan calm.)
    """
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


def dijkstra_wind_NE(grid: Grid, start: Pos, goal: Pos, calm: List[List[bool]]) -> int:
    """
    H->X, csak Észak (x-1) és Kelet (y+1).
    Költség az induló cellától függ:
      calm: 50
      szeles: Észak 55, Kelet 70
    """
    INF = 10**18
    sx, sy = start
    gx, gy = goal

    dist = [[INF] * grid.w for _ in range(grid.h)]
    dist[sx][sy] = 0
    pq = [(0, sx, sy)]

    while pq:
        d, x, y = heapq.heappop(pq)
        if d != dist[x][y]:
            continue
        if (x, y) == (gx, gy):
            return d

        base = 50 if calm[x][y] else None

        # North
        nx, ny = x - 1, y
        if nx >= 0:
            c = base if base is not None else 55
            nd = d + c
            if nd < dist[nx][ny]:
                dist[nx][ny] = nd
                heapq.heappush(pq, (nd, nx, ny))

        # East
        nx, ny = x, y + 1
        if ny < grid.w:
            c = base if base is not None else 70
            nd = d + c
            if nd < dist[nx][ny]:
                dist[nx][ny] = nd
                heapq.heappush(pq, (nd, nx, ny))

    return -1


# ----------------------------
# Cost editor parsing
# ----------------------------

def parse_cost_editor(text: str) -> Tuple[Dict[str, int], Set[str], List[str]]:
    """
    Sor formátumok:
      . 1
      ~ 2
      ^ 5
      # X
      # BLOCK
    Komment: # a sor elején (pl. "# this is comment") vagy üres sor.
    Vissza:
      cost_map: char -> cost
      blocked: tiltott karakterek
      warnings: list[str]
    """
    cost_map: Dict[str, int] = {}
    blocked: Set[str] = set()
    warnings: List[str] = []

    lines = text.splitlines()
    for idx, raw in enumerate(lines, start=1):
        ln = raw.strip()
        if not ln:
            continue
        # komment sor: ha a sor "csak komment" (vezető '# '), akkor ignore
        if ln.startswith("#") and (len(ln) == 1 or ln[1].isspace()):
            continue

        parts = ln.split()
        if len(parts) < 2:
            warnings.append(f"Cost editor line {idx}: ignored (need: <CHAR> <COST|X>) -> '{raw}'")
            continue

        ch = parts[0]
        if len(ch) != 1:
            warnings.append(f"Cost editor line {idx}: first token must be 1 char -> '{raw}'")
            continue

        val = parts[1].upper()
        if val in ("X", "BLOCK", "BLOCKED", "WALL", "INF", "NONE"):
            blocked.add(ch)
            if ch in cost_map:
                del cost_map[ch]
            continue

        try:
            c = int(parts[1])
            if c < 0:
                warnings.append(f"Cost editor line {idx}: negative cost not supported -> '{raw}'")
                continue
            cost_map[ch] = c
            if ch in blocked:
                blocked.remove(ch)
        except ValueError:
            warnings.append(f"Cost editor line {idx}: invalid cost '{parts[1]}' -> '{raw}'")

    return cost_map, blocked, warnings


# ----------------------------
# GUI
# ----------------------------

class App(tk.Tk):
    def __init__(self):
        super().__init__()
        self.title("Grid Lab + Cost editor + WIND mode")
        self.geometry("1040x820")

        self.path_var = tk.StringVar(value="")
        self.pad_var = tk.StringVar(value="~")
        self.diag_var = tk.BooleanVar(value=False)

        self.land_chars_var = tk.StringVar(value="123456789")  # komponensekhez
        self.water_chars_var = tk.StringVar(value="~.")        # szigetgráfhoz

        self.k_var = tk.IntVar(value=10)

        # Mode switch
        self.mode_var = tk.StringVar(value="lab")  # "lab" | "wind"

        self.do_components = tk.BooleanVar(value=True)
        self.do_bfs_ST = tk.BooleanVar(value=True)
        self.do_01 = tk.BooleanVar(value=False)
        self.do_dijkstra = tk.BooleanVar(value=True)
        self.do_island_graph = tk.BooleanVar(value=True)

        # Cost editor related
        self.default_cost_var = tk.IntVar(value=1)
        self.use_digit_rule_var = tk.BooleanVar(value=True)

        self._build()

    def _build(self):
        top = ttk.Frame(self, padding=10)
        top.pack(fill="x")

        ttk.Label(top, text="Input file:").grid(row=0, column=0, sticky="w")
        ttk.Entry(top, textvariable=self.path_var, width=78).grid(row=0, column=1, sticky="we", padx=6)
        ttk.Button(top, text="Browse…", command=self.browse).grid(row=0, column=2, sticky="e")

        ttk.Label(top, text="Pad char:").grid(row=1, column=0, sticky="w", pady=(8, 0))
        ttk.Entry(top, textvariable=self.pad_var, width=5).grid(row=1, column=1, sticky="w", pady=(8, 0))
        ttk.Checkbutton(top, text="8-direction (diag)", variable=self.diag_var).grid(row=1, column=2, sticky="e", pady=(8, 0))

        mode = ttk.LabelFrame(self, text="Mode", padding=10)
        mode.pack(fill="x", padx=10, pady=8)

        ttk.Radiobutton(
            mode,
            text="Lab (components/BFS/Dijkstra/cost editor)",
            value="lab",
            variable=self.mode_var
        ).grid(row=0, column=0, sticky="w")

        ttk.Radiobutton(
            mode,
            text="VERSENY: Szél feladat (H → X, csak Észak+Kelet)",
            value="wind",
            variable=self.mode_var
        ).grid(row=0, column=1, sticky="w", padx=12)

        cfg = ttk.LabelFrame(self, text="Character rules (for components / island graph)", padding=10)
        cfg.pack(fill="x", padx=10, pady=8)

        ttk.Label(cfg, text="Land chars (components/islands):").grid(row=0, column=0, sticky="w")
        ttk.Entry(cfg, textvariable=self.land_chars_var, width=30).grid(row=0, column=1, sticky="w", padx=6)

        ttk.Label(cfg, text="Water chars (island graph):").grid(row=1, column=0, sticky="w", pady=(6, 0))
        ttk.Entry(cfg, textvariable=self.water_chars_var, width=30).grid(row=1, column=1, sticky="w", padx=6, pady=(6, 0))

        ttk.Label(cfg, text="K (max water steps):").grid(row=0, column=2, sticky="w")
        ttk.Spinbox(cfg, from_=0, to=100_000, textvariable=self.k_var, width=10).grid(row=0, column=3, sticky="w", padx=6)

        algo = ttk.LabelFrame(self, text="Algorithms to run (LAB mode)", padding=10)
        algo.pack(fill="x", padx=10, pady=8)

        ttk.Checkbutton(algo, text="Connected components (islands)", variable=self.do_components).grid(row=0, column=0, sticky="w")
        ttk.Checkbutton(algo, text="BFS shortest path S→T (if S and T exist)", variable=self.do_bfs_ST).grid(row=0, column=1, sticky="w")
        ttk.Checkbutton(algo, text="0–1 BFS from S (cost editor must be 0/1; else warning)", variable=self.do_01).grid(row=1, column=0, sticky="w", pady=(6, 0))
        ttk.Checkbutton(algo, text="Dijkstra from S (uses cost editor)", variable=self.do_dijkstra).grid(row=1, column=1, sticky="w", pady=(6, 0))
        ttk.Checkbutton(algo, text="Island graph reachability (≤K water) + tribes", variable=self.do_island_graph).grid(row=2, column=0, sticky="w", pady=(6, 0))

        ce = ttk.LabelFrame(self, text="Cost editor (LAB mode) char -> cost | X/BLOCK = blocked", padding=10)
        ce.pack(fill="x", padx=10, pady=8)

        ce_top = ttk.Frame(ce)
        ce_top.pack(fill="x")

        ttk.Label(ce_top, text="Default cost (if not listed):").pack(side="left")
        ttk.Spinbox(ce_top, from_=0, to=1_000_000, textvariable=self.default_cost_var, width=10).pack(side="left", padx=6)

        ttk.Checkbutton(ce_top, text="Digit rule (0-9 cost = digit value if not listed)", variable=self.use_digit_rule_var).pack(side="left", padx=12)

        self.cost_text = tk.Text(ce, height=8, wrap="none")
        self.cost_text.pack(fill="x", expand=False)

        self.cost_text.insert(
            "1.0",
            ". 1\n"
            "~ 2\n"
            "^ 5\n"
            "# X\n"
            "# (lines starting with '# ' are comments)\n"
        )

        runbar = ttk.Frame(self, padding=10)
        runbar.pack(fill="x")
        ttk.Button(runbar, text="Run", command=self.run).pack(side="left")
        ttk.Button(runbar, text="Clear log", command=self.clear_log).pack(side="left", padx=8)

        self.log = tk.Text(self, wrap="word", height=22)
        self.log.pack(fill="both", expand=True, padx=10, pady=(0, 10))

    def browse(self):
        p = filedialog.askopenfilename(
            title="Select map txt",
            filetypes=[("Text files", "*.txt"), ("All files", "*.*")]
        )
        if p:
            self.path_var.set(p)

    def clear_log(self):
        self.log.delete("1.0", "end")

    def logln(self, s: str):
        self.log.insert("end", s + "\n")
        self.log.see("end")

    def run(self):
        path = self.path_var.get().strip()
        if not path:
            messagebox.showerror("Missing file", "Please choose an input file.")
            return

        pad = self.pad_var.get()
        if len(pad) != 1:
            messagebox.showerror("Pad char", "Pad char must be exactly 1 character.")
            return

        try:
            grid = Grid.read_from_file(path, pad=pad)
        except Exception as e:
            messagebox.showerror("Read error", str(e))
            return

        # --- MODE SWITCH ---
        if self.mode_var.get() == "wind":
            self.logln(f"Loaded: {path}")
            self.logln(f"Grid size: h={grid.h}, w={grid.w}")
            self.logln("[WIND] Mode ON: H → X, only North+East")

            Hs = grid.find_char("H")
            Xs = grid.find_char("X")
            if not Hs or not Xs:
                self.logln("[WIND] Missing 'H' or 'X' on the map.")
                self.logln("Done.")
                return

            hpos = Hs[0]
            xpos = Xs[0]
            self.logln(f"[WIND] H={hpos} X={xpos}")

            calm = build_calm_mask(grid)
            ans = dijkstra_wind_NE(grid, hpos, xpos, calm)
            self.logln(f"[WIND] Answer (seconds) = {ans}")
            self.logln("Done.")
            return

        # ---- LAB MODE BELOW ----
        diag = self.diag_var.get()
        land_chars = self.land_chars_var.get()
        water_chars = self.water_chars_var.get()
        K = int(self.k_var.get())

        # Cost editor parse
        cost_raw = self.cost_text.get("1.0", "end")
        cost_map, blocked, warnings = parse_cost_editor(cost_raw)
        default_cost = int(self.default_cost_var.get())
        use_digit_rule = self.use_digit_rule_var.get()

        land_set = set(land_chars)
        water_set = set(water_chars)

        def is_land(ch: str) -> bool:
            return ch in land_set

        def is_water(ch: str) -> bool:
            return ch in water_set

        def passable(ch: str) -> bool:
            return ch not in blocked

        self.logln(f"Loaded: {path}")
        self.logln(f"Grid size: h={grid.h}, w={grid.w}, diag={diag}")
        self.logln(f"Components land='{land_chars}' | IslandGraph water='{water_chars}' K={K}")
        self.logln(f"Cost editor: entries={len(cost_map)}, blocked={len(blocked)}, default_cost={default_cost}, digit_rule={use_digit_rule}")
        if warnings:
            self.logln("Cost editor warnings:")
            for w in warnings[:15]:
                self.logln("  - " + w)
            if len(warnings) > 15:
                self.logln(f"  ... and {len(warnings)-15} more")
        self.logln("-" * 70)

        n_islands = 0
        islands = None
        island_id = None

        if self.do_components.get() or self.do_island_graph.get():
            n_islands, islands, island_id = connected_components(grid, is_land=is_land, diag=diag)
            if self.do_components.get():
                self.logln(f"[Components] islands = {n_islands}")

        if self.do_bfs_ST.get():
            S = grid.find_char("S")
            T = grid.find_char("T")
            if not S or not T:
                self.logln("[BFS S→T] No 'S' or 'T' found. Skipping.")
            else:
                s, t = S[0], T[0]
                dist, parent = bfs(grid, s, passable=passable, diag=diag)
                d = dist[t[0]][t[1]]
                self.logln(f"[BFS S→T] distance (steps) = {d}")
                if d != -1:
                    path_cells = reconstruct(parent, s, t)
                    self.logln(f"[BFS S→T] path cells = {len(path_cells) if path_cells else '??'}")

        if self.do_01.get():
            S = grid.find_char("S")
            if not S:
                self.logln("[0–1 BFS] No 'S' found. Skipping.")
            else:
                s = S[0]
                non01 = sorted({v for v in cost_map.values() if v not in (0, 1)})
                if non01:
                    self.logln(f"[0–1 BFS] WARNING: non 0/1 costs: {non01[:10]} (0–1 BFS not valid for general costs).")

                def cost01(ch: str) -> Optional[int]:
                    if ch in blocked:
                        return None
                    if ch in cost_map:
                        return cost_map[ch]
                    if use_digit_rule and ch.isdigit():
                        return int(ch)
                    return default_cost

                _ = bfs01(grid, s, cost01=cost01, diag=diag)
                self.logln("[0–1 BFS] computed distance grid from S using cost editor.")

        if self.do_dijkstra.get():
            S = grid.find_char("S")
            T = grid.find_char("T")
            if not S:
                self.logln("[Dijkstra] No 'S' found. Skipping.")
            else:
                s = S[0]

                def cost(ch: str) -> Optional[int]:
                    if ch in blocked:
                        return None
                    if ch in cost_map:
                        return cost_map[ch]
                    if use_digit_rule and ch.isdigit():
                        return int(ch)
                    return default_cost

                distd = dijkstra(grid, s, cost=cost, diag=diag)
                self.logln("[Dijkstra] computed cost grid from S.")

                if T:
                    t = T[0]
                    c = distd[t[0]][t[1]]
                    self.logln(f"[Dijkstra] cost S → T = {c}")
                else:
                    self.logln("[Dijkstra] No 'T' found (full cost map computed).")

        if self.do_island_graph.get():
            if n_islands == 0:
                self.logln("[Island graph] No islands found. Skipping.")
            else:
                adj = island_graph_water_reach(grid, islands, island_id, is_water=is_water, K=K, diag=diag)
                comps_g = graph_components(adj)
                self.logln(f"[Island graph] tribes (connected components) = {len(comps_g)}")
                sizes = sorted((len(c) for c in comps_g), reverse=True)
                self.logln(f"[Island graph] top sizes = {sizes[:10]}")

        self.logln("-" * 70)
        self.logln("Done.")


if __name__ == "__main__":
    App().mainloop()
