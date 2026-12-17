# Fastest Python 3.13 Maze Shortest-Path Solver

[![make.fun](https://make.fun/badge/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447.svg)](https://make.fun/bounty/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447?utm_source=github)
[![rank](https://make.fun/badge/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447/dian566/maze-shortest-path-dec17/rank.svg)](https://make.fun/bounty/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447?utm_source=github)
[![reward](https://make.fun/badge/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447/dian566/maze-shortest-path-dec17/reward.svg)](https://make.fun/bounty/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447?utm_source=github)

Entry for the [make.fun](https://make.fun/bounty/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447) bounty
"Fastest Python 3.13 Maze Shortest-Path Solver": read the mazes in the only
`/input/<id>.in` file (separated by exactly one empty line, no count line)
and write one answer per maze to `/output/<id>.out` — the fewest
4-directional moves from `S` to `E`, or `-1` when `E` is unreachable.
Entries that pass every hidden test are ranked by least CPU time.

## How it works

Each maze is flattened into one padded byte grid (stride = columns + 1, a
wall column joining the rows and a wall row above and below), so neighbour
indices are always in bounds and never wrap around an edge, with or without
a wall border. Then, per maze:

- **Large, not wall-dense mazes** first try A* with a Manhattan heuristic
  and a bucket (Dial) priority queue — `f = g + h` is a small integer, so
  buckets indexed by `f` beat a heap, and popping each bucket
  last-in-first-out dives toward the goal among equal-`f` cells. On open,
  pillar, room and lightly-walled mazes this expands little more than the
  path itself. A short flood out of `E` runs first, so an `E` shut in a
  small region answers `-1` at once instead of letting A* roam `S`'s whole
  region.
- **A* is capped**: if it expands too many cells, or its `f` climbs far
  past the Manhattan distance (serpentines, wall-split grids), it gives up
  and the maze falls back to bidirectional BFS.
- **Bidirectional BFS** always expands the smaller frontier over one signed
  distance list (`1` wall, `0` unseen, `d + 2` reached from `S`,
  `-(d + 2)` reached from `E`), so meeting the other side gives the exact
  total immediately. Small mazes and wall-dense mazes (perfect mazes, dense
  random walls) go straight here.

Verified against the kit's public examples and against a brute-force BFS on
thousands of random mazes (1×N, N×1, no border, unreachable, `S` next to
`E`, and large mazes exercising both the A* and fallback paths).

## Run it

```bash
python3 -P -s main.py            # reads /input/<id>.in, writes /output/<id>.out
python3 -P -s main.py in.txt out.txt
```

Python 3.13, standard library only, no network.
