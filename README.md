# Fastest Python 3.13 Maze Shortest-Path Solver

[![make.fun](https://make.fun/badge/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447.svg)](https://make.fun/bounty/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447)
[![rank](https://make.fun/badge/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447/Hasanrdp/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447/rank.svg)](https://make.fun/bounty/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447)
[![reward](https://make.fun/badge/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447/Hasanrdp/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447/reward.svg)](https://make.fun/bounty/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447)

Entry for the make.fun bounty
[u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447](https://make.fun/bounty/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447):
read the mazes in `/input/<id>.in` (several per file, separated by a blank
line) and write one shortest-path length per maze to `/output/<id>.out`,
or `-1` when the exit cannot be reached. Among entries passing every
hidden test, the least total CPU time wins.

## How it works

No single search is fastest on every maze shape, so `main.py` classifies
each maze from cheap byte counts (wall density, horizontal wall runs) and
picks the cheapest exact method:

- **No walls** — the answer is the Manhattan distance.
- **Perfect mazes, dense walls, serpentines** — a level-by-level BFS over
  the flat byte grid. The newline column acts as a wall, so flat indexing
  never wraps between rows; visited cells are marked in place.
- **Open and lightly walled grids** — A* with a Manhattan heuristic,
  depth-first tie-breaking and packed-integer heap keys, under a pop
  budget. If the budget runs out the heuristic was not guiding well and
  another method takes over.
- **Random walls in between** — bit-parallel BFS: one Python integer
  holds the whole frontier and each level is a few bigint shifts. If the
  reached area grows too slowly (a long corridor), it aborts to the flat
  BFS rather than paying a whole-grid step per move.

Every method is exact and deterministic; the fallbacks only change speed,
never the answer.

## Local check

Against the kit's public examples (`ex1-brief`, `ex2-edges`,
`p1-practice`) the output matches the reference byte for byte, and the
practice file (6 mazes, 276 KB) runs in about 75 ms wall time locally
including Python start-up. A 3,000-maze random fuzz against a brute-force
BFS found no mismatches.

## License

MIT — see [LICENSE](LICENSE).
