# SPDX-License-Identifier: MIT
"""Tests for main.py: kit examples, edge cases, random vs reference BFS."""

import random
import unittest
from collections import deque

import main


def reference(rows):
    """Plain BFS over (row, col) pairs; the trusted oracle."""
    height, width = len(rows), len(rows[0])
    start = goal = None
    for r, row in enumerate(rows):
        for c, cell in enumerate(row):
            if cell == "S":
                start = (r, c)
            elif cell == "E":
                goal = (r, c)
    dist = {start: 0}
    queue = deque([start])
    while queue:
        r, c = queue.popleft()
        if (r, c) == goal:
            return dist[(r, c)]
        for dr, dc in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            nr, nc = r + dr, c + dc
            if (0 <= nr < height and 0 <= nc < width
                    and rows[nr][nc] != "#" and (nr, nc) not in dist):
                dist[(nr, nc)] = dist[(r, c)] + 1
                queue.append((nr, nc))
    return -1


def solve(rows):
    return main.solve_maze("\n".join(rows).encode())


class KitExamplesTest(unittest.TestCase):
    def test_ex1_brief(self):
        data = (b"#####\n#S.E#\n#####\n\n"
                b"#####\n#S#E#\n#####\n\n"
                b"#######\n#S....#\n#.###.#\n#...#E#\n#######\n")
        self.assertEqual(main.solve_bytes(data), [2, -1, 6])

    def test_ex2_edges(self):
        mazes = [
            (["SE"], 1),
            (["S", "E"], 1),
            (["S.", ".E"], 2),
            (["S#", "#E"], -1),
            (["..S", "E.."], 3),
            (["S..", "###", "E.."], -1),
            (["S#E"], -1),
            (["E", ".", "#", "S"], -1),
            (["S" + "." * 28 + "E"], 29),
            (["#######", "#S...##", "###.#.#", "#...#.#",
              "#.###.#", "#....E#", "#######"], 12),
            ([".....", ".###.", ".#E#.", ".#.#.", ".....", "..S.."], 3),
            (["S....", ".....", ".....", "....E"], 7),
            (["S.#..", "..#..", ".#...", "...#E"], 9),
            (["#####", "#S#.#", "#.#.#", "#...#", "###E#"], 5),
            # The kit's long row / long column, regenerated at size.
            (["." + "S" + "." * 1813 + "E" + "." * 184], 1814),
            (["."] * 5 + ["S"] + ["."] * 1144 + ["E"] + ["."] * 5, 1145),
        ]
        data = ("\n\n".join("\n".join(rows) for rows, _ in mazes)
                + "\n").encode()
        self.assertEqual(main.solve_bytes(data),
                         [expected for _, expected in mazes])


class EdgeCasesTest(unittest.TestCase):
    def test_single_row_and_column(self):
        self.assertEqual(solve(["S....E"]), 5)
        self.assertEqual(solve(["S", ".", ".", "E"]), 3)
        self.assertEqual(solve(["ES"]), 1)
        self.assertEqual(solve(["S#E"]), -1)

    def test_wrap_traps(self):
        # S at a row end, E at the next row start: no wrap-around move.
        self.assertEqual(solve(["..S", "E.."]), 3)
        self.assertEqual(solve(["##S", "E##"]), -1)
        # Top row must not wrap to the bottom row.
        self.assertEqual(solve(["S..", "###", "..E"]), -1)
        self.assertEqual(solve(["..E", "###", "S.."]), -1)

    def test_no_path_and_enclosed(self):
        self.assertEqual(solve(["#####", "#S#E#", "#####"]), -1)
        self.assertEqual(solve(["S....", "#####", "....E"]), -1)
        self.assertEqual(solve(["S....", "..#..", "..#E."]), 5)

    def test_open_grid_is_manhattan(self):
        rows = ["." * 300 for _ in range(200)]
        rows[0] = "S" + rows[0][1:]
        rows[-1] = rows[-1][:-1] + "E"
        self.assertEqual(solve(rows), 199 + 299)


class RandomVsReferenceTest(unittest.TestCase):
    def test_random_small(self):
        rng = random.Random(20261218)
        for _ in range(600):
            height = rng.randint(1, 24)
            width = rng.randint(1, 24)
            if height * width < 2:
                continue
            density = rng.choice([0.0, 0.1, 0.25, 0.37, 0.45, 0.6])
            cells = ["#" if rng.random() < density else "."
                     for _ in range(height * width)]
            i, j = rng.sample(range(height * width), 2)
            cells[i], cells[j] = "S", "E"
            rows = ["".join(cells[r * width:(r + 1) * width])
                    for r in range(height)]
            self.assertEqual(solve(rows), reference(rows), rows)

    def test_random_large_sparse_bucket_path(self):
        # Large + sparse + far apart exercises probe -> bucket A*.
        rng = random.Random(7)
        height, width = 160, 200
        cells = ["#" if rng.random() < 0.18 else "."
                 for _ in range(height * width)]
        cells[0], cells[-1] = "S", "E"
        rows = ["".join(cells[r * width:(r + 1) * width])
                for r in range(height)]
        self.assertEqual(solve(rows), reference(rows))

    def test_random_large_medium_bitset_path(self):
        rng = random.Random(8)
        height, width = 180, 180
        cells = ["#" if rng.random() < 0.36 else "."
                 for _ in range(height * width)]
        cells[width // 2], cells[-width // 2] = "S", "E"
        rows = ["".join(cells[r * width:(r + 1) * width])
                for r in range(height)]
        self.assertEqual(solve(rows), reference(rows))

    def test_serpentine_wide_corridor(self):
        # Density 0.25 but a single winding corridor: the probe must
        # keep the cell search instead of handing over to A*.
        height, width, corridor = 200, 220, 3
        rows, band = [], 0
        for r in range(height):
            if (r + 1) % (corridor + 1) == 0 and r < height - 1:
                gap = width - 1 if band % 2 == 0 else 0
                row = ["#"] * width
                row[gap] = "."
                rows.append("".join(row))
                band += 1
            else:
                rows.append("." * width)
        rows[0] = "S" + rows[0][1:]
        last = list(rows[-1])
        last[0] = "E"
        rows[-1] = "".join(last)
        self.assertEqual(solve(rows), reference(rows))

    def test_perfect_maze(self):
        rng = random.Random(9)
        height, width = 121, 161
        grid = [["#"] * width for _ in range(height)]
        stack = [(1, 1)]
        grid[1][1] = "."
        while stack:
            y, x = stack[-1]
            options = [(y + dy, x + dx)
                       for dy, dx in ((2, 0), (-2, 0), (0, 2), (0, -2))
                       if 0 < y + dy < height - 1
                       and 0 < x + dx < width - 1
                       and grid[y + dy][x + dx] == "#"]
            if not options:
                stack.pop()
                continue
            ny, nx = rng.choice(options)
            grid[(y + ny) // 2][(x + nx) // 2] = "."
            grid[ny][nx] = "."
            stack.append((ny, nx))
        grid[1][1] = "S"
        grid[height - 2][width - 2] = "E"
        rows = ["".join(row) for row in grid]
        self.assertEqual(solve(rows), reference(rows))


if __name__ == "__main__":
    unittest.main()
