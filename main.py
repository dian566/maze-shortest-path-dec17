"""Fastest maze shortest-path solver (Python 3.13, standard library only).

Reads the only /input/<id>.in file: one or more mazes separated by exactly
one empty line, no count line. Writes one answer per maze to
/output/<id>.out: the fewest 4-directional moves from S to E, or -1.

Strategy, chosen per maze:
  * A maze is flattened into one padded byte grid (stride = columns + 1,
    a wall column joining the rows and a wall row above and below), so
    every neighbour index is always in bounds and never wraps around an
    edge, whether or not the maze has a wall border.
  * Large mazes that are not wall-dense first try A* with a Manhattan
    heuristic and a bucket (Dial) priority queue: f = g + h is a small
    integer, so buckets indexed by f beat a heap, and popping each bucket
    last-in-first-out dives toward the goal among equal-f cells. On open,
    pillar, room and lightly-walled mazes this expands little more than
    the path itself.
  * A* is capped: if it expands too many cells, or its f climbs far past
    the Manhattan distance, the heuristic is clearly not guiding
    (serpentines, wall-split grids), so it gives up and the maze is
    solved by bidirectional BFS instead, always expanding the smaller
    frontier. One signed distance list encodes everything there:
    1 = wall, 0 = unseen, d + 2 = reached from S in d moves,
    -(d + 2) = reached from E in d moves, so meeting the other side
    gives the exact total at once.
  * Small mazes and wall-dense mazes (perfect mazes, dense random walls)
    go straight to bidirectional BFS, where A*'s per-cell overhead and
    misleading heuristic would only slow things down.
"""

import os
import sys

# translate table: '#' (35) -> 1 (wall), every other byte -> 0 (open)
_TAB = bytes([0] * 35 + [1] + [0] * 220)


def solve_bi(grid, w, s, e):
    """Bidirectional BFS on the padded grid; exact shortest length or -1."""
    dist = list(grid.translate(_TAB))
    dist[s] = 2
    dist[e] = -2
    fa = [s]
    fb = [e]
    da = 0
    db = 0
    while fa and fb:
        if len(fa) <= len(fb):
            da += 1
            mark = da + 2
            nf = []
            append = nf.append
            for u in fa:
                v = u - 1
                dv = dist[v]
                if dv == 0:
                    dist[v] = mark
                    append(v)
                elif dv < 0:
                    return da - dv - 2
                v = u + 1
                dv = dist[v]
                if dv == 0:
                    dist[v] = mark
                    append(v)
                elif dv < 0:
                    return da - dv - 2
                v = u - w
                dv = dist[v]
                if dv == 0:
                    dist[v] = mark
                    append(v)
                elif dv < 0:
                    return da - dv - 2
                v = u + w
                dv = dist[v]
                if dv == 0:
                    dist[v] = mark
                    append(v)
                elif dv < 0:
                    return da - dv - 2
            fa = nf
        else:
            db += 1
            mark = -(db + 2)
            nf = []
            append = nf.append
            for u in fb:
                v = u - 1
                dv = dist[v]
                if dv == 0:
                    dist[v] = mark
                    append(v)
                elif dv > 1:
                    return db + dv - 2
                v = u + 1
                dv = dist[v]
                if dv == 0:
                    dist[v] = mark
                    append(v)
                elif dv > 1:
                    return db + dv - 2
                v = u - w
                dv = dist[v]
                if dv == 0:
                    dist[v] = mark
                    append(v)
                elif dv > 1:
                    return db + dv - 2
                v = u + w
                dv = dist[v]
                if dv == 0:
                    dist[v] = mark
                    append(v)
                elif dv > 1:
                    return db + dv - 2
            fb = nf
    return -1


def solve_astar(grid, w, s, e, cap, state):
    """A* with Manhattan heuristic and Dial buckets.

    Returns the exact shortest length, -1 if unreachable, or None if the
    expansion cap is hit or f climbs more than 800 past the Manhattan
    distance (the caller then falls back to bidirectional BFS).
    state bytes: 1 wall, 0 unseen, 3 in a bucket, 2 settled.
    """
    g = [0] * len(grid)
    ey, ex = divmod(e, w)
    sy, sx = divmod(s, w)
    f0 = abs(sx - ex) + abs(sy - ey)
    buckets = [None] * (f0 + 2 * cap + 16)
    buckets[f0] = [s]
    state[s] = 3
    cur = f0
    remaining = 1
    expanded = 0
    while remaining:
        b = buckets[cur] if cur < len(buckets) else None
        if not b:
            cur += 1
            if cur > f0 + 800:
                return None
            continue
        u = b.pop()
        remaining -= 1
        if state[u] == 2:
            continue
        state[u] = 2
        expanded += 1
        if expanded > cap:
            return None
        gu = g[u] + 1
        y, x = divmod(u, w)

        v = u - 1
        st = state[v]
        if st == 0 or (st == 3 and gu < g[v]):
            if v == e:
                return gu
            state[v] = 3
            g[v] = gu
            f = gu + abs(x - 1 - ex) + abs(y - ey)
            if f >= len(buckets):
                buckets.extend([None] * (f - len(buckets) + 1024))
            bb = buckets[f]
            if bb is None:
                buckets[f] = [v]
            else:
                bb.append(v)
            remaining += 1

        v = u + 1
        st = state[v]
        if st == 0 or (st == 3 and gu < g[v]):
            if v == e:
                return gu
            state[v] = 3
            g[v] = gu
            f = gu + abs(x + 1 - ex) + abs(y - ey)
            if f >= len(buckets):
                buckets.extend([None] * (f - len(buckets) + 1024))
            bb = buckets[f]
            if bb is None:
                buckets[f] = [v]
            else:
                bb.append(v)
            remaining += 1

        v = u - w
        st = state[v]
        if st == 0 or (st == 3 and gu < g[v]):
            if v == e:
                return gu
            state[v] = 3
            g[v] = gu
            f = gu + abs(x - ex) + abs(y - 1 - ey)
            if f >= len(buckets):
                buckets.extend([None] * (f - len(buckets) + 1024))
            bb = buckets[f]
            if bb is None:
                buckets[f] = [v]
            else:
                bb.append(v)
            remaining += 1

        v = u + w
        st = state[v]
        if st == 0 or (st == 3 and gu < g[v]):
            if v == e:
                return gu
            state[v] = 3
            g[v] = gu
            f = gu + abs(x - ex) + abs(y + 1 - ey)
            if f >= len(buckets):
                buckets.extend([None] * (f - len(buckets) + 1024))
            bb = buckets[f]
            if bb is None:
                buckets[f] = [v]
            else:
                bb.append(v)
            remaining += 1
    return -1


def solve_maze(rows):
    c = len(rows[0])
    w = c + 1
    pad = b"#" * w
    grid = pad + b"#".join(rows) + pad
    s = grid.find(83)  # 'S'
    e = grid.find(69)  # 'E'
    n = len(grid)
    if n >= 30000 and grid.count(35) * 100 <= 42 * n:
        cap = n // 16
        sy, sx = divmod(s, w)
        ey, ex = divmod(e, w)
        if abs(sx - ex) + abs(sy - ey) <= cap:
            # A*'s blind spot is an E shut in a small region while S roams
            # a huge one: it would expand S's whole region before giving
            # up. Flood a few thousand cells out of E first; if that
            # region ends, the answer is -1, and if it reaches S, that
            # distance is exact. The flood marks are then cleared and the
            # same state array is handed to A*.
            state = bytearray(grid.translate(_TAB))
            state[e] = 2
            frontier = [e]
            visited = [e]
            d = 0
            while frontier and len(visited) <= 2500:
                d += 1
                nf = []
                append = nf.append
                for u in frontier:
                    for v in (u - 1, u + 1, u - w, u + w):
                        if v == s:
                            return d
                        if state[v] == 0:
                            state[v] = 2
                            append(v)
                            visited.append(v)
                frontier = nf
            if not frontier:
                return -1
            for v in visited:
                state[v] = 0
            ans = solve_astar(grid, w, s, e, cap, state)
            if ans is not None:
                return ans
    return solve_bi(grid, w, s, e)


def main():
    in_path = None
    out_path = None
    if len(sys.argv) > 2:
        in_path, out_path = sys.argv[1], sys.argv[2]
    elif len(sys.argv) > 1:
        in_path = sys.argv[1]
    else:
        try:
            names = [nm for nm in os.listdir("/input") if nm.endswith(".in")]
        except OSError:
            names = []
        if names:
            in_path = "/input/" + names[0]
            out_path = "/output/" + names[0][:-3] + ".out"

    if in_path is not None:
        with open(in_path, "rb") as fh:
            data = fh.read()
    else:
        data = sys.stdin.buffer.read()

    answers = []
    for chunk in data.rstrip(b"\n").split(b"\n\n"):
        if chunk:
            answers.append(str(solve_maze(chunk.split(b"\n"))))
    text = "\n".join(answers) + "\n"

    if out_path is not None:
        parent = os.path.dirname(out_path)
        if parent:
            os.makedirs(parent, exist_ok=True)
        with open(out_path, "w") as fh:
            fh.write(text)
    else:
        sys.stdout.write(text)


if __name__ == "__main__":
    main()
