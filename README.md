# Fastest Python 3.13 Maze Shortest-Path Solver

[![make.fun competition](https://make.fun/badge/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447.svg)](https://make.fun/c/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447)
[![make.fun rank](https://make.fun/badge/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447/pasukangaming/maze-solver-20261218/rank.svg)](https://make.fun/c/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447)
[![make.fun reward](https://make.fun/badge/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447/pasukangaming/maze-solver-20261218/reward.svg)](https://make.fun/c/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447)

Reads the single `/input/<id>.in` file (one or more mazes separated by a
blank line, cells `# . S E`), and writes `/output/<id>.out` with one
integer per maze: the number of 4-directional moves on a shortest
S→E path, or `-1` when E is unreachable. `MAKEFUN_INPUT_DIR` /
`MAKEFUN_OUTPUT_DIR` override the directories for local runs.
Python 3.13, standard library only (`os`).

## Algorithm

No single search wins on every maze shape, so `main.py` picks an engine
per maze from its size, wall density and S–E separation — the thresholds
come from benchmarking each engine against the others on open grids,
random walls (10–37%), perfect/looped mazes, serpentines, wall-line
splits and enclosed-E shapes at up to 500×600:

- **No walls** → Manhattan distance immediately.
- **Few walls** → a full wall row/column between S and E is detected by
  counting walls per row/column and answered `-1` at once.
- **Wall-sparse, S far from E** → bucket A* (Dial's algorithm): Manhattan
  heuristic, buckets indexed by `f = g + h` scanned forward only, LIFO
  inside a bucket so the search stays in a narrow corridor. On a
  500×600 random maze at 10% walls this explores ~16k cells instead of
  the ~180k a plain BFS touches.
- **Medium density, medium size** → bidirectional BFS over Python big
  ints as bit sets: one level is a few C-speed shifts/ANDs over the
  whole grid (`int(translated_bytes, 2)` builds the open-cell mask,
  the newline column becoming a wall bit that blocks wrap-around).
- **Everything else** → bidirectional BFS cell by cell over a padded
  `bytearray` (stride `C+1`, newline column and padding rows are walls,
  so neighbours are `p±1`, `p±stride` with no bounds checks), always
  expanding the smaller frontier, visited marked in the grid itself, and
  a signed distance list making meeting candidates exact.

The A* and bit-set engines are reached through a short bidirectional-BFS
**probe**: if the probe solves the maze (enclosed E, close S/E) its
answer stands; if its frontier stays narrow (serpentine corridors) the
cell search simply carries on; only a wide frontier hands over. That
keeps every engine's worst case — A* flooding an enclosed component,
bit sets crawling a 150k-step serpentine — from ever being paid.

Parsing is bytes-only: read the file once, split on blank lines, and
translate each maze with a 256-byte table straight into the search grid.

## Tests

`python3 -m unittest test_main` — kit examples (brief + edges), single
row/column, wrap-around traps, no-path/enclosed, open-grid Manhattan,
seeded random mazes against a plain reference BFS, and large sparse /
medium / serpentine / perfect mazes exercising each engine. The kit's
`ex1`, `ex2` and `p1` examples also match byte-for-byte (`cmp`) when run
through the env-dir interface.
