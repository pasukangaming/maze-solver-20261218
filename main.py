# SPDX-License-Identifier: MIT
"""Fastest maze shortest-path solver.

Reads one input file holding one or more mazes separated by a blank line
and writes one integer per maze: the number of 4-directional moves on a
shortest S->E path, or -1 when E is unreachable.

Strategy, per maze (chosen from wall density, size and S-E separation,
after benchmarking each engine against the others on open, random-wall,
perfect/looped, serpentine, split and enclosed shapes):
  * no walls at all        -> Manhattan distance, O(1) after parsing;
  * a full wall row/column between S and E (few walls) -> -1 at once;
  * wall-sparse, S far from E -> a short bidirectional-BFS probe (which
                              settles enclosed / close / narrow-frontier
                              mazes), then bucket A* (Dial's algorithm,
                              Manhattan heuristic, LIFO within a bucket);
  * medium density, medium size -> the same probe, then bidirectional
                              BFS over Python big ints used as bit sets;
  * everything else        -> bidirectional BFS cell by cell over a padded
                              bytearray, always expanding the smaller
                              frontier, visited marked in the grid itself.
The probe and the bit-set search bail out to the cell search when the
frontier stays narrow (corridors / serpentines), so no engine's worst
case is ever paid in full.
"""

import os

# Cell grid encoding after translation: 0 = open and unvisited,
# 1 = visited from S, 2 = visited from E, 3 = wall / newline / padding.
_CELL_TABLE = bytes(
    0 if byte in (46, 83, 69) else 3 for byte in range(256)
)
# Bit-set encoding: '1' for open cells, '0' for everything else, so that
# int(translated, 2) is the open-cell mask with stride C + 1 (the newline
# column becomes a wall bit and prevents left/right wrap-around).
_BIT_TABLE = bytes(
    49 if byte in (46, 83, 69) else 48 for byte in range(256)
)

_INF = 1 << 30


def _cell_bfs(chunk, cols, rows, s_idx, e_idx, probe_cap=0):
    """Bidirectional BFS over a padded bytearray grid.

    The chunk keeps its newline separators: with stride cols+1 the newline
    column is a wall, and one padding row of walls above and below makes
    all four neighbour offsets (p-1, p+1, p-stride, p+stride) safe with no
    bounds or modulo checks.  A signed distance list (positive from S,
    negative from E, magnitude = distance+1) makes meeting candidates
    exact even though the smaller frontier is expanded each level.

    With probe_cap > 0 this runs as a probe for a faster engine: once
    more than probe_cap cells are expanded it returns None (the caller
    restarts with that engine), unless the average frontier stayed
    narrow -- a corridor shape the cell search handles best itself, in
    which case it simply carries on to the answer.
    """
    stride = cols + 1
    wall = b"\x03" * stride
    grid = bytearray(wall + chunk.translate(_CELL_TABLE) + wall + wall)
    start = s_idx + stride
    goal = e_idx + stride
    grid[start] = 1
    grid[goal] = 2
    dist = [0] * len(grid)
    dist[start] = 1
    dist[goal] = -1
    front_a = [start]
    front_b = [goal]
    depth_a = 0
    depth_b = 0
    best = _INF
    expanded = 0
    while front_a and front_b:
        if probe_cap:
            expanded += len(front_a) if len(front_a) <= len(front_b) \
                else len(front_b)
            if expanded > probe_cap:
                if expanded < 20 * (depth_a + depth_b + 1):
                    probe_cap = 0  # narrow frontier: finish it here
                else:
                    return None
        # Any still-undiscovered path of length L forces
        # depth_a + depth_b <= L - 1 (its crossing edge joins the two
        # unexpanded frontiers), so once the depths sum to `best` no
        # shorter path can appear.
        if depth_a + depth_b >= best:
            break
        if len(front_a) <= len(front_b):
            nxt = []
            append = nxt.append
            store = depth_a + 2
            for pos in front_a:
                q = pos - 1
                byte = grid[q]
                if not byte:
                    grid[q] = 1
                    dist[q] = store
                    append(q)
                elif byte == 2:
                    total = depth_a - dist[q]
                    if total < best:
                        best = total
                q = pos + 1
                byte = grid[q]
                if not byte:
                    grid[q] = 1
                    dist[q] = store
                    append(q)
                elif byte == 2:
                    total = depth_a - dist[q]
                    if total < best:
                        best = total
                q = pos - stride
                byte = grid[q]
                if not byte:
                    grid[q] = 1
                    dist[q] = store
                    append(q)
                elif byte == 2:
                    total = depth_a - dist[q]
                    if total < best:
                        best = total
                q = pos + stride
                byte = grid[q]
                if not byte:
                    grid[q] = 1
                    dist[q] = store
                    append(q)
                elif byte == 2:
                    total = depth_a - dist[q]
                    if total < best:
                        best = total
            front_a = nxt
            depth_a += 1
        else:
            nxt = []
            append = nxt.append
            store = -(depth_b + 2)
            for pos in front_b:
                q = pos - 1
                byte = grid[q]
                if not byte:
                    grid[q] = 2
                    dist[q] = store
                    append(q)
                elif byte == 1:
                    total = depth_b + dist[q]
                    if total < best:
                        best = total
                q = pos + 1
                byte = grid[q]
                if not byte:
                    grid[q] = 2
                    dist[q] = store
                    append(q)
                elif byte == 1:
                    total = depth_b + dist[q]
                    if total < best:
                        best = total
                q = pos - stride
                byte = grid[q]
                if not byte:
                    grid[q] = 2
                    dist[q] = store
                    append(q)
                elif byte == 1:
                    total = depth_b + dist[q]
                    if total < best:
                        best = total
                q = pos + stride
                byte = grid[q]
                if not byte:
                    grid[q] = 2
                    dist[q] = store
                    append(q)
                elif byte == 1:
                    total = depth_b + dist[q]
                    if total < best:
                        best = total
            front_b = nxt
            depth_b += 1
    return best if best != _INF else -1


def _bitset_bfs(chunk, cols, rows, s_idx, e_idx):
    """Bidirectional BFS with big-int bit sets, one level at a time.

    Returns the exact distance, -1 for no path, or None to ask the caller
    to fall back to the cell search (narrow frontier / over-long path:
    shapes where per-level big-int work stops paying off).
    """
    stride = cols + 1
    size = len(chunk)
    open_mask = int(chunk.translate(_BIT_TABLE), 2)
    front_a = 1 << (size - 1 - s_idx)
    front_b = 1 << (size - 1 - e_idx)
    seen_a = front_a
    seen_b = front_b
    depth_a = 0
    depth_b = 0
    level_cap = 4 * (rows + cols) + 64
    while True:
        front_a = (
            (front_a << 1) | (front_a >> 1)
            | (front_a << stride) | (front_a >> stride)
        ) & open_mask & ~seen_a
        if not front_a:
            return -1
        depth_a += 1
        if front_a & seen_b:
            return depth_a + depth_b
        seen_a |= front_a

        front_b = (
            (front_b << 1) | (front_b >> 1)
            | (front_b << stride) | (front_b >> stride)
        ) & open_mask & ~seen_b
        if not front_b:
            return -1
        depth_b += 1
        if front_b & seen_a:
            return depth_a + depth_b
        seen_b |= front_b

        if depth_a + depth_b > level_cap:
            return None
        if depth_a % 32 == 0 and front_a.bit_count() < 16 \
                and front_b.bit_count() < 16:
            # Corridor-like maze: the frontier never widened, so the
            # cell search (which pays per visited cell, not per level
            # over the whole grid) is the right tool.
            return None


def _bucket_astar(chunk, cols, rows, s_idx, e_idx):
    """A* with a Manhattan heuristic and Dial buckets (f = g + h).

    Edge costs are 1 and h is consistent, so f never decreases along a
    push and buckets can be scanned forward only; LIFO order inside a
    bucket prefers deeper cells, which keeps the search in a narrow
    corridor on open / sparse mazes.  A cell may be re-pushed with a
    better g; stale bucket entries are recognised by g + h != f.
    """
    stride = cols + 1
    wall = b"\x03" * stride
    grid = bytearray(wall + chunk.translate(_CELL_TABLE) + wall + wall)
    start = s_idx + stride
    goal = e_idx + stride
    goal_row, goal_col = divmod(goal, stride)
    start_row, start_col = divmod(start, stride)
    dist = [_INF] * len(grid)
    dist[start] = 0
    grid[start] = 3
    h_start = abs(start_row - goal_row) + abs(start_col - goal_col)
    buckets = [[] for _ in range(2 * h_start + 65)]
    buckets[h_start].append(start)
    f = h_start
    while f < len(buckets):
        bucket = buckets[f]
        while bucket:
            pos = bucket.pop()
            g = dist[pos]
            row, col = divmod(pos, stride)
            h = abs(row - goal_row) + abs(col - goal_col)
            if g + h != f:
                continue
            if pos == goal:
                return g
            ng = g + 1
            q = pos - 1
            if not grid[q] and dist[q] > ng:
                dist[q] = ng
                nf = ng + h + (-1 if col > goal_col else 1)
                while nf >= len(buckets):
                    buckets.append([])
                buckets[nf].append(q)
            q = pos + 1
            if not grid[q] and dist[q] > ng:
                dist[q] = ng
                nf = ng + h + (-1 if col < goal_col else 1)
                while nf >= len(buckets):
                    buckets.append([])
                buckets[nf].append(q)
            q = pos - stride
            if not grid[q] and dist[q] > ng:
                dist[q] = ng
                nf = ng + h + (-1 if row > goal_row else 1)
                while nf >= len(buckets):
                    buckets.append([])
                buckets[nf].append(q)
            q = pos + stride
            if not grid[q] and dist[q] > ng:
                dist[q] = ng
                nf = ng + h + (-1 if row < goal_row else 1)
                while nf >= len(buckets):
                    buckets.append([])
                buckets[nf].append(q)
        f += 1
    return -1


def solve_maze(chunk):
    """Shortest S->E move count for one maze chunk (no trailing LF)."""
    newline = chunk.find(b"\n")
    if newline < 0:
        cols = len(chunk)
        rows = 1
    else:
        cols = newline
        rows = (len(chunk) + 1) // (cols + 1)
    s_idx = chunk.find(b"S")
    e_idx = chunk.find(b"E")
    cells = rows * cols
    if cells >= 4096:
        walls = chunk.count(b"#")
        stride = cols + 1
        s_row, s_col = divmod(s_idx, stride)
        e_row, e_col = divmod(e_idx, stride)
        manhattan = abs(s_row - e_row) + abs(s_col - e_col)
        if walls == 0:
            return manhattan
        if walls <= 2 * max(rows, cols):
            # Few walls: a full wall row/column between S and E is the
            # classic sparse no-path shape; spot it by counting the
            # walls in each row and column they occupy.
            per_row = {}
            per_col = {}
            pos = chunk.find(b"#")
            while pos >= 0:
                row, col = divmod(pos, stride)
                per_row[row] = per_row.get(row, 0) + 1
                per_col[col] = per_col.get(col, 0) + 1
                pos = chunk.find(b"#", pos + 1)
            for row, count in per_row.items():
                if count == cols and (s_row < row < e_row
                                      or e_row < row < s_row):
                    return -1
            for col, count in per_col.items():
                if count == rows and (s_col < col < e_col
                                      or e_col < col < s_col):
                    return -1
        if manhattan * manhattan * 2 > cells:
            # S and E far apart for the area: a guided / bit-parallel
            # engine can beat exploring the whole diamond, after a
            # probe settles enclosed and narrow-frontier shapes.
            probe_cap = 4096 if cells >= 65536 else 2048
            if walls * 100 <= cells * 32:
                answer = _cell_bfs(chunk, cols, rows, s_idx, e_idx,
                                   probe_cap)
                if answer is not None:
                    return answer
                return _bucket_astar(chunk, cols, rows, s_idx, e_idx)
            if walls * 100 <= cells * 42 and cells <= 160000:
                answer = _cell_bfs(chunk, cols, rows, s_idx, e_idx,
                                   probe_cap)
                if answer is not None:
                    return answer
                answer = _bitset_bfs(chunk, cols, rows, s_idx, e_idx)
                if answer is not None:
                    return answer
    return _cell_bfs(chunk, cols, rows, s_idx, e_idx)


def solve_bytes(data):
    """Answers for a whole input file's bytes, one int per maze."""
    answers = []
    for chunk in data.split(b"\n\n"):
        if chunk.endswith(b"\n"):
            chunk = chunk[:-1]
        if chunk:
            answers.append(solve_maze(chunk))
    return answers


def main():
    in_dir = os.environ.get("MAKEFUN_INPUT_DIR") or "/input"
    out_dir = os.environ.get("MAKEFUN_OUTPUT_DIR") or "/output"
    name = None
    for entry in os.listdir(in_dir):
        if entry.endswith(".in"):
            name = entry
            break
    if name is None:
        return
    with open(os.path.join(in_dir, name), "rb") as handle:
        data = handle.read()
    answers = solve_bytes(data)
    text = "\n".join(map(str, answers))
    if text:
        text += "\n"
    os.makedirs(out_dir, exist_ok=True)
    with open(os.path.join(out_dir, name[:-3] + ".out"), "w") as handle:
        handle.write(text)


if __name__ == "__main__":
    main()
