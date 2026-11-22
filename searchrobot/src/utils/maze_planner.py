"""
maze_planner.py
---------------
Builds a 7x7 graph representation of the robot's maze using two-digit
'row + col' coordinates ('00' to '66'):
  - Top-left cell     = '00' (row 0, col 0)
  - Top-right cell    = '06' (row 0, col 6)
  - Bottom-left cell  = '60' (row 6, col 0)
  - Bottom-right cell = '66' (row 6, col 6)
  - Start / Exit cell = '63' (row 6, col 3)
  - Red dot example   = '31' (row 3, col 1)
  - Missing lines     = '33' and '24'

Computes:
  1. The shortest exit sequence from every single cell out of the maze (via BFS).
  2. The shortest full-coverage exploration tour starting at '63' that visits
     all 49 cells (via All-Pairs BFS + Randomized Greedy + 2-opt local search).
  3. An ASCII printout to visually verify wall placements.
  4. A C++ header file ('maze_data.h') ready to #include in your Arduino sketch.
"""

from collections import deque  # Double-ended queue for fast O(1) BFS popleft() operations
import random                  # Used for randomized tie-breaking in tour optimization

# ---------------------------------------------------------------------------
# 1. GRID & WALL CONFIGURATION ('00' = Top-Left, '66' = Bottom-Right)
# ---------------------------------------------------------------------------

GRID_SIZE = 7

# Vertical walls sitting BETWEEN adjacent columns (c, c + 1).
# Each list has 7 booleans corresponding to rows 0 (top) down to 6 (bottom).
# True  = a physical wall blocks movement between the two columns at that row.
# False = the passage between those two columns is open.
VERTICAL_WALLS = {
    # Row:   0      1     2     3     4      5      6
    (0, 1): [False, True,  True,  True,  True,  False, False],
    (1, 2): [True,  False, False, True,  True,  False, True],
    (2, 3): [True,  True,  True,  False, False, False, False],
    (3, 4): [False, True,  False, False, False, True,  True],
    (4, 5): [True,  False, True,  True,  False, False, False],
    (5, 6): [False, False, False, False, True,  True,  False],
}

# Horizontal walls sitting BETWEEN adjacent rows (r, r + 1).
# Each list has 7 booleans corresponding to columns 0 (left) to 6 (right).
# True  = a physical wall blocks movement between the two rows at that column.
# False = the passage between those two rows is open.
HORIZONTAL_WALLS = {
    # Col:   0      1      2      3      4      5      6
    (0, 1): [False, False, False, False, True,  True,  False],
    (1, 2): [False, True,  False, False, False, True,  True],
    (2, 3): [False, False, False, True,  False, False, True],
    (3, 4): [False, False, True,  True,  False, True,  False],
    (4, 5): [False, False, True,  False, True,  False, False],
    (5, 6): [True,  False, False, True,  False, True,  False],
}

# Cells where the brown guide line was erased (robot uses dead-reckoning/walls here)
MISSING_LINE_CELLS = {"33", "24"}

# The square where the robot enters and exits the maze (row 6, col 3)
START_CELL = "63"


# ---------------------------------------------------------------------------
# 2. MAZE GRAPH CONSTRUCTION
# ---------------------------------------------------------------------------

def cell_name(r: int, c: int) -> str:
    """
    Formats zero-based (row, col) indices into a two-digit string ID.
    Example: r=0, c=0 -> '00' | r=3, c=1 -> '31' | r=6, c=3 -> '63'
    """
    return f"{r}{c}"


def build_maze() -> dict:
    """
    Creates a dictionary containing all 49 cells ('00' through '66').
    Each direction ('north', 'south', 'east', 'west') maps to:
      - Another cell's ID (e.g., '53') if the path is open
      - 'WALL' if an internal wall or outer perimeter blocks that direction
      - 'EXIT' if stepping south from '63'
    """
    maze = {}

    for r in range(GRID_SIZE):
        for c in range(GRID_SIZE):
            cid = cell_name(r, c)
            neighbors = {}

            # --- Check NORTH neighbor (upward, row r - 1) ---
            if r == 0 or HORIZONTAL_WALLS[(r - 1, r)][c]:
                neighbors["north"] = "WALL"
            else:
                neighbors["north"] = cell_name(r - 1, c)

            # --- Check SOUTH neighbor (downward, row r + 1) ---
            if r == GRID_SIZE - 1:
                neighbors["south"] = "EXIT" if cid == START_CELL else "WALL"
            elif HORIZONTAL_WALLS[(r, r + 1)][c]:
                neighbors["south"] = "WALL"
            else:
                neighbors["south"] = cell_name(r + 1, c)

            # --- Check EAST neighbor (rightward, col c + 1) ---
            if c == GRID_SIZE - 1 or VERTICAL_WALLS[(c, c + 1)][r]:
                neighbors["east"] = "WALL"
            else:
                neighbors["east"] = cell_name(r, c + 1)

            # --- Check WEST neighbor (leftward, col c - 1) ---
            if c == 0 or VERTICAL_WALLS[(c - 1, c)][r]:
                neighbors["west"] = "WALL"
            else:
                neighbors["west"] = cell_name(r, c - 1)

            # Save the completed cell record
            maze[cid] = {
                "id": cid,
                "neighbors": neighbors,
                "has_line": cid not in MISSING_LINE_CELLS,
                "exit_route": [],
            }

    return maze


# ---------------------------------------------------------------------------
# 3. SHORTEST EXIT PATHS (BACKWARD BFS FROM EXIT '63')
# ---------------------------------------------------------------------------

def compute_exit_routes(maze: dict) -> None:
    """
    Runs Breadth-First Search (BFS) starting AT the exit ('63') and expanding
    outward to all 49 cells. Because BFS explores layer-by-layer, the first
    time it reaches any cell is guaranteed to be the shortest possible exit path.
    """
    # Start queue at '63'. Once at '63', one 'south' step exits the maze.
    queue = deque([START_CELL])
    visited = {START_CELL: ["south"]}

    # Helper lookup to invert directions as we step backward away from the exit
    opposite = {
        "north": "south",
        "south": "north",
        "east": "west",
        "west": "east",
    }

    while queue:
        curr = queue.popleft()

        for direction, nxt in maze[curr]["neighbors"].items():
            if nxt in maze and nxt not in visited:
                # Prepend the reverse step onto curr's exit route
                visited[nxt] = [opposite[direction]] + visited[curr]
                queue.append(nxt)

    for cid, route in visited.items():
        maze[cid]["exit_route"] = route


# ---------------------------------------------------------------------------
# 4. OPTIMAL FULL-MAZE EXPLORATION TOUR
# ---------------------------------------------------------------------------

def shortest_path(maze: dict, start: str, goal: str) -> list:
    """
    Standard BFS that returns the shortest list of moves (e.g. ['west', 'north'])
    needed to travel from `start` cell to `goal` cell.
    """
    if start == goal:
        return []

    queue = deque([(start, [])])
    seen = {start}

    while queue:
        curr, path = queue.popleft()
        for direction, nxt in maze[curr]["neighbors"].items():
            if nxt == goal:
                return path + [direction]
            if nxt in maze and nxt not in seen:
                seen.add(nxt)
                queue.append((nxt, path + [direction]))

    raise ValueError(f"No path exists between {start} and {goal}")


def compute_optimal_exploration_route(maze: dict, restarts: int = 300) -> list:
    """
    Finds a minimum-step walk starting at '63' that visits every one of the 49
    cells at least once (used to search the whole maze for the 3 cylinders).
    """
    nodes = list(maze.keys())

    # Precompute shortest move sequences and step distances between all cell pairs
    pair_paths = {u: {v: shortest_path(maze, u, v) for v in nodes} for u in nodes}
    dist = {u: {v: len(pair_paths[u][v]) for v in nodes} for u in nodes}

    best_order = None
    best_cost = float("inf")

    for seed in range(restarts):
        rng = random.Random(seed)
        unvisited = set(nodes) - {START_CELL}
        order = [START_CELL]
        curr = START_CELL

        # Step A: Randomized Nearest-Neighbor tour construction
        while unvisited:
            min_d = min(dist[curr][v] for v in unvisited)
            candidates = [v for v in unvisited if dist[curr][v] == min_d]
            nxt = rng.choice(candidates)
            order.append(nxt)
            unvisited.remove(nxt)
            curr = nxt

        # Step B: 2-opt local search (keeps START_CELL fixed at index 0)
        improved = True
        while improved:
            improved = False
            for i in range(1, len(order) - 1):
                for j in range(i + 1, len(order)):
                    new_order = order[:i] + order[i : j + 1][::-1] + order[j + 1 :]
                    cost = sum(
                        dist[new_order[k]][new_order[k + 1]]
                        for k in range(len(new_order) - 1)
                    )
                    if cost < best_cost:
                        order = new_order
                        best_cost = cost
                        best_order = order
                        improved = True

        cost = sum(dist[order[k]][order[k + 1]] for k in range(len(order) - 1))
        if cost < best_cost:
            best_cost = cost
            best_order = order

    # Flatten the winning cell visit order into individual step-by-step moves
    full_moves = []
    for k in range(len(best_order) - 1):
        full_moves.extend(pair_paths[best_order[k]][best_order[k + 1]])

    return full_moves


# ---------------------------------------------------------------------------
# 5. VISUAL VERIFICATION & ARDUINO C++ CODE GENERATION
# ---------------------------------------------------------------------------

def print_ascii_maze(maze: dict) -> None:
    """
    Prints an ASCII drawing of the maze from row 0 (top) down to row 6 (bottom):
      'S' = Start/Exit cell ('63')
      '.' = Cell where the brown guide line is missing ('33', '24')
    """
    print("\n--- MAZE VERIFICATION ('00' = Top-Left, '66' = Bottom-Right) ---")
    print("   " + "".join(f"  {c} " for c in range(GRID_SIZE)))

    # Loop from row 0 (top) down to row 6 (bottom)
    for r in range(GRID_SIZE):
        # Print horizontal walls along the NORTH (top) edge of row r
        top_line = "   +"
        for c in range(GRID_SIZE):
            cid = cell_name(r, c)
            blocked = maze[cid]["neighbors"]["north"] == "WALL"
            top_line += "---+" if blocked else "   +"
        print(top_line)

        # Print cell interiors and vertical walls along the EAST (right) edge
        mid_line = f" {r} |"
        for c in range(GRID_SIZE):
            cid = cell_name(r, c)
            marker = " . " if not maze[cid]["has_line"] else "   "
            if cid == START_CELL:
                marker = " S "
            blocked_east = maze[cid]["neighbors"]["east"] == "WALL"
            mid_line += marker + ("|" if blocked_east else " ")
        print(mid_line)

    # Print outer SOUTH wall along the bottom of row 6 (leaving '63' open for Exit)
    bot_line = "   +"
    for c in range(GRID_SIZE):
        cid = cell_name(GRID_SIZE - 1, c)
        blocked = maze[cid]["neighbors"]["south"] == "WALL"
        bot_line += "---+" if blocked else "   +"
    print(bot_line)


def export_arduino_header(maze: dict, explore_moves: list, filename: str = "maze_data.h") -> None:
    """
    Generates a C++ header file ('maze_data.h') containing all 49 cells in row-major
    order ('00'..'06', '10'..'16', ..., '60'..'66'), so index = row * 7 + col.
    """
    dir_char = {"north": "N", "south": "S", "east": "E", "west": "W"}
    ordered_ids = [cell_name(r, c) for r in range(GRID_SIZE) for c in range(GRID_SIZE)]
    id_to_idx = {cid: idx for idx, cid in enumerate(ordered_ids)}

    def encode_neighbor(val: str) -> int:
        if val == "WALL":
            return -1
        if val == "EXIT":
            return -2
        return id_to_idx[val]

    lines = [
        "#ifndef MAZE_DATA_H",
        "#define MAZE_DATA_H",
        "",
        "#include <stdint.h>",
        "",
        "// Special neighbor codes",
        "#define CELL_WALL -1",
        "#define CELL_EXIT -2",
        "",
        "// Helper macro to convert (row, col) into MAZE[] index (0..48)",
        "#define CELL_IDX(r, c) ((r) * 7 + (c))",
        "",
        "struct Cell {",
        "  const char* name;",
        "  int8_t north;",
        "  int8_t south;",
        "  int8_t east;",
        "  int8_t west;",
        "  bool hasLine;",
        "  const char* exitRoute; // e.g. \"SSSSSEESES\"",
        "};",
        "",
        "const Cell MAZE[49] = {",
    ]

    for cid in ordered_ids:
        c = maze[cid]
        nb = c["neighbors"]
        exit_str = "".join(dir_char[d] for d in c["exit_route"])
        has_line_str = "true" if c["has_line"] else "false"
        comment = f"// N:{nb['north']}, S:{nb['south']}, E:{nb['east']}, W:{nb['west']}"
        lines.append(
            f'  {{"{cid}", {encode_neighbor(nb["north"])}, {encode_neighbor(nb["south"])}, '
            f'{encode_neighbor(nb["east"])}, {encode_neighbor(nb["west"])}, {has_line_str}, "{exit_str}"}}, {comment}'
        )

    explore_str = "".join(dir_char[d] for d in explore_moves)
    lines += [
        "};",
        "",
        f"const uint8_t START_CELL_IDX = {id_to_idx[START_CELL]}; // '{START_CELL}'",
        f'const char EXPLORATION_ROUTE[] = "{explore_str}";',
        f"const uint16_t EXPLORATION_LEN = {len(explore_str)};",
        "",
        "#endif",
    ]

    with open(filename, "w") as f:
        f.write("\n".join(lines))
    print(f"\nExported Arduino header to '{filename}' ({len(explore_str)} exploration steps).")


# ---------------------------------------------------------------------------
# 6. MAIN ENTRY POINT
# ---------------------------------------------------------------------------

if __name__ == "__main__":
    maze = build_maze()
    compute_exit_routes(maze)
    explore_moves = compute_optimal_exploration_route(maze)

    print_ascii_maze(maze)
    print("\nExample Cell '31' (red dot):", maze["31"])
    print("Example Cell '33' (missing line):", maze["33"])
    print(f"Optimal Full-Maze Exploration ({len(explore_moves)} steps):", explore_moves[:15], "...")

    export_arduino_header(maze, explore_moves)
