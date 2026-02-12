# wind_width_solver.py
# Fut: python wind_width_solver.py archipelago.txt out_path.txt
#
# Cél: H -> X útvonal (N/S/E/W) úgy, hogy
#   - idő <= 43200 mp
#   - ne lépjen szárazföldre (szárazföld = '1'..'9')
#   - szélcsendes zóna: digit cellától BALRA k cella calm
#   - lépésköltség az INDULÓ cellától függ:
#       calm: 50 mind a 4 irányba
#       szeles: N/S 55, E 70, W 35
#   - pontozás: minél több különböző szárazföld-cella legyen legalább egyszer látható
# Láthatóság maszk (11x11) a user által megadott minta.

from __future__ import annotations
import sys
import heapq
from dataclasses import dataclass
from typing import List, Tuple, Optional, Iterable, Set

Pos = Tuple[int, int]

TIME_LIMIT = 43200

# 11x11 visibility mask (H is center, '*' visible)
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
    return ch.isdigit()  # 1..9


def passable(ch: str) -> bool:
    # nem léphetünk szárazföldre
    return not is_land(ch)


def build_calm_mask(grid: Grid) -> List[List[bool]]:
    """
    calm[x][y] True, ha digit-szabály alapján szélcsendes:
    ha grid[x][y] digit k, akkor BALRA k cella calm.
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


def move_cost(calm: List[List[bool]], x: int, y: int, dirch: str) -> int:
    """
    Költség az INDULÓ cellától (x,y) függ.
    calm: 50 minden irányba
    szeles: N/S 55, E 70, W 35
    """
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
    # (nx, ny, direction char from (x,y) -> (nx,ny))
    if x - 1 >= 0:       yield (x - 1, y, "N")
    if x + 1 < grid.h:   yield (x + 1, y, "S")
    if y - 1 >= 0:       yield (x, y - 1, "W")
    if y + 1 < grid.w:   yield (x, y + 1, "E")


def dijkstra_from_start(grid: Grid, start: Pos, calm: List[List[bool]]) -> List[List[int]]:
    INF = 10**18
    dist = [[INF] * grid.w for _ in range(grid.h)]
    sx, sy = start
    dist[sx][sy] = 0
    pq = [(0, sx, sy)]
    while pq:
        d, x, y = heapq.heappop(pq)
        if d != dist[x][y]:
            continue
        for nx, ny, dirch in neighbors4(grid, x, y):
            if not passable(grid.get(nx, ny)):
                continue
            c = move_cost(calm, x, y, dirch)
            nd = d + c
            if nd < dist[nx][ny]:
                dist[nx][ny] = nd
                heapq.heappush(pq, (nd, nx, ny))
    return dist


def dijkstra_to_goal_reverse(grid: Grid, goal: Pos, calm: List[List[bool]]) -> List[List[int]]:
    """
    dist_to_goal[p] = minimális idő p-ből a goal-ba (előre-mozgás szerint),
    de ezt reverse Dijkstra-val számoljuk:
      állapot u = "jelenlegi csomópont a visszafelé keresésben" (valójában előre útban: u egy köztes/cél)
      predecessor p olyan, hogy p -> u egy legális előre él,
      relax: dist[p] = dist[u] + cost(p->u)  (költség az előre induló p cellától függ!)
    """
    INF = 10**18
    dist = [[INF] * grid.w for _ in range(grid.h)]
    gx, gy = goal
    dist[gx][gy] = 0
    pq = [(0, gx, gy)]
    while pq:
        d, ux, uy = heapq.heappop(pq)
        if d != dist[ux][uy]:
            continue

        # u-hoz tartozó összes lehetséges előd p: p szomszédja u-nak
        # és p->u irány alapján számoljuk a költséget p-ből
        # p = (ux+1,uy) akkor p->u = N
        px = ux + 1
        if px < grid.h and passable(grid.get(px, uy)):
            c = move_cost(calm, px, uy, "N")
            nd = d + c
            if nd < dist[px][uy]:
                dist[px][uy] = nd
                heapq.heappush(pq, (nd, px, uy))

        # p = (ux-1,uy) akkor p->u = S
        px = ux - 1
        if px >= 0 and passable(grid.get(px, uy)):
            c = move_cost(calm, px, uy, "S")
            nd = d + c
            if nd < dist[px][uy]:
                dist[px][uy] = nd
                heapq.heappush(pq, (nd, px, uy))

        # p = (ux,uy+1) akkor p->u = W
        py = uy + 1
        if py < grid.w and passable(grid.get(ux, py)):
            c = move_cost(calm, ux, py, "W")
            nd = d + c
            if nd < dist[ux][py]:
                dist[ux][py] = nd
                heapq.heappush(pq, (nd, ux, py))

        # p = (ux,uy-1) akkor p->u = E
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
    """
    Greedy: minden lépésnél olyan irányt választ, ami még biztosan beér a limitbe,
    és maximalizálja (új látható szárazföld) / (lépésköltség)-et.
    Vissza: (út string, eltelt idő, szélesség)
    """
    INF = 10**18
    sx, sy = start
    gx, gy = goal

    if dist_to_goal[sx][sy] >= INF:
        raise RuntimeError("Nincs út startból a célba (passable korlátozással).")

    x, y = sx, sy
    t = 0
    path_chars: List[str] = []

    seen: Set[int] = set()
    apply_visible(grid, x, y, seen)

    # Biztonsági limit, nehogy végtelen ciklus bugnál
    step_cap = grid.h * grid.w * 20

    for _ in range(step_cap):
        if (x, y) == (gx, gy):
            return ("".join(path_chars), t, len(seen))

        best = None  # (score, -gain, fallback_metric, dirch, nx, ny, cost)
        # Candidate moves
        for nx, ny, dirch in neighbors4(grid, x, y):
            if not passable(grid.get(nx, ny)):
                continue
            c = move_cost(calm, x, y, dirch)
            # Feasibility: must still be able to reach goal within time limit
            dtg = dist_to_goal[nx][ny]
            if dtg >= INF:
                continue
            if t + c + dtg > TIME_LIMIT:
                continue

            gain = visible_gain(grid, nx, ny, seen)
            score = gain / c if c > 0 else float("inf")

            # tie-break: közelebb a célhoz (kisebb dist_to_goal)
            fallback_metric = dtg

            cand = (score, gain, -fallback_metric, dirch, nx, ny, c)
            if best is None or cand > best:
                best = cand

        if best is None:
            # Nincs "pontvadász" lépés, menjünk biztosan a cél felé (shortest-ish)
            best2 = None  # (-(c+dtg), dirch, nx, ny, c)
            for nx, ny, dirch in neighbors4(grid, x, y):
                if not passable(grid.get(nx, ny)):
                    continue
                c = move_cost(calm, x, y, dirch)
                dtg = dist_to_goal[nx][ny]
                if dtg >= INF:
                    continue
                if t + c + dtg > TIME_LIMIT:
                    continue
                val = -(c + dtg)
                cand2 = (val, dirch, nx, ny, c)
                if best2 is None or cand2 > best2:
                    best2 = cand2

            if best2 is None:
                raise RuntimeError("Beragadtam: nincs lépés, amivel időben célba érnék.")
            _, dirch, nx, ny, c = best2
        else:
            _, _, _, dirch, nx, ny, c = best

        # apply move
        path_chars.append(dirch)
        t += c
        x, y = nx, ny
        apply_visible(grid, x, y, seen)

    raise RuntimeError("Step cap elérve (valószínű bug vagy túl hosszú körözés).")


def main():
    if len(sys.argv) < 2:
        print("Usage: python wind_width_solver.py archipelago.txt [out.txt]")
        sys.exit(1)

    in_path = sys.argv[1]
    out_path = sys.argv[2] if len(sys.argv) >= 3 else "solution.txt"

    grid = Grid.read_from_file(in_path, pad="~")
    start = grid.find_char("H")
    goal = grid.find_char("X")
    if start is None or goal is None:
        raise SystemExit("ERROR: 'H' vagy 'X' hiányzik a térképről.")

    calm = build_calm_mask(grid)

    # Reverse dijkstra: min idő minden cellából a célba
    dist_to_goal = dijkstra_to_goal_reverse(grid, goal, calm)

    # Greedy út generálás
    path, time_spent, width = greedy_build_path(grid, start, goal, calm, dist_to_goal)

    # Validáció: idő, cél
    if time_spent > TIME_LIMIT:
        raise SystemExit(f"ERROR: túllépte az időlimitet: {time_spent} > {TIME_LIMIT}")

    with open(out_path, "w", encoding="utf-8") as f:
        f.write(path + "\n")

    print(f"OK: wrote {out_path}")
    print(f"Steps: {len(path)}")
    print(f"Time:  {time_spent} sec (limit {TIME_LIMIT})")
    print(f"Width: {width} (unique land cells seen)")


if __name__ == "__main__":
    main()
