"""A* local path planner for the UAV grid environment.

Coordinate convention: Coord = (row, col).
Movement costs: orthogonal = 1, diagonal = sqrt(2).
Diagonal moves are rejected when either adjacent orthogonal cell is blocked,
so the UAV cannot cut across obstacle corners.
"""

import heapq
import math
from typing import Dict, List, Optional, Tuple

from environment import Coord, GridMap


class AStarPathfinder:
    def __init__(self, grid_map: GridMap):
        """Create a pathfinder for the supplied GridMap."""
        self.grid_map: GridMap = grid_map
        # (source node index, destination node index) -> complete grid-cell path
        self.path_cache: Dict[Tuple[int, int], List[Coord]] = {}

    def heuristic(self, a: Coord, b: Coord) -> float:
        """Octile-distance heuristic for 8-direction movement."""
        dx = abs(a[0] - b[0])
        dy = abs(a[1] - b[1])
        diagonal_steps = min(dx, dy)
        straight_steps = max(dx, dy) - diagonal_steps
        return diagonal_steps * math.sqrt(2.0) + straight_steps

    def get_neighbors(self, pos: Coord) -> List[Tuple[Coord, float]]:
        """Return walkable 8-neighbors and their movement costs."""
        row, col = pos
        neighbors: List[Tuple[Coord, float]] = []

        straight_moves = (
            (-1, 0, 1.0),
            (1, 0, 1.0),
            (0, -1, 1.0),
            (0, 1, 1.0),
        )
        diagonal_moves = (
            (-1, -1, math.sqrt(2.0)),
            (-1, 1, math.sqrt(2.0)),
            (1, -1, math.sqrt(2.0)),
            (1, 1, math.sqrt(2.0)),
        )

        # Store the validity of adjacent orthogonal cells. A diagonal move
        # is allowed only if both cells beside that diagonal are walkable.
        straight_valid: Dict[Tuple[int, int], bool] = {}
        for dr, dc, cost in straight_moves:
            next_cell = (row + dr, col + dc)
            is_valid = self.grid_map.is_walkable(next_cell)
            straight_valid[(dr, dc)] = is_valid
            if is_valid:
                neighbors.append((next_cell, cost))

        for dr, dc, cost in diagonal_moves:
            next_cell = (row + dr, col + dc)
            if not self.grid_map.is_walkable(next_cell):
                continue
            if not straight_valid.get((dr, 0), False):
                continue
            if not straight_valid.get((0, dc), False):
                continue
            neighbors.append((next_cell, cost))

        return neighbors

    def find_path(self, start: Coord, goal: Coord) -> Tuple[List[Coord], float]:
        """Find an optimal path from start to goal using A*.

        Returns (path, cost). If either endpoint is invalid or no route exists,
        returns ([], infinity). If start == goal, returns ([start], 0).
        """
        if not self.grid_map.is_walkable(start):
            return [], float("inf")
        if not self.grid_map.is_walkable(goal):
            return [], float("inf")
        if start == goal:
            return [start], 0.0

        open_heap: List[Tuple[float, float, Coord]] = []
        start_h = self.heuristic(start, goal)
        heapq.heappush(open_heap, (start_h, 0.0, start))

        came_from: Dict[Coord, Optional[Coord]] = {start: None}
        g_score: Dict[Coord, float] = {start: 0.0}
        closed = set()

        while open_heap:
            _, current_g, current = heapq.heappop(open_heap)

            # Ignore outdated heap entries.
            if current_g > g_score.get(current, float("inf")) + 1e-12:
                continue
            if current in closed:
                continue

            if current == goal:
                return self._reconstruct_path(came_from, goal), current_g

            closed.add(current)

            for neighbor, move_cost in self.get_neighbors(current):
                tentative_g = current_g + move_cost
                if tentative_g + 1e-12 >= g_score.get(neighbor, float("inf")):
                    continue

                came_from[neighbor] = current
                g_score[neighbor] = tentative_g
                f_score = tentative_g + self.heuristic(neighbor, goal)
                heapq.heappush(open_heap, (f_score, tentative_g, neighbor))

        return [], float("inf")

    def _reconstruct_path(
        self,
        came_from: Dict[Coord, Optional[Coord]],
        goal: Coord,
    ) -> List[Coord]:
        """Reconstruct a path by following predecessor cells."""
        path = [goal]
        current = goal

        while True:
            previous = came_from[current]
            if previous is None:
                break
            current = previous
            path.append(current)

        path.reverse()
        return path

    def _has_line_of_sight(self, start: Coord, end: Coord) -> bool:
        """Check whether the segment between two cell centers is obstacle-free.

        This is a supercover grid traversal: cells touched by the segment are
        checked, including both side cells when the segment passes exactly
        through a grid corner. This matches the no-corner-cutting A* rule.
        """
        if not self.grid_map.is_walkable(start):
            return False
        if not self.grid_map.is_walkable(end):
            return False

        row0, col0 = start
        row1, col1 = end

        delta_col = abs(col1 - col0)
        delta_row = abs(row1 - row0)
        step_col = 1 if col1 > col0 else -1 if col1 < col0 else 0
        step_row = 1 if row1 > row0 else -1 if row1 < row0 else 0

        col = col0
        row = row0
        moved_col = 0
        moved_row = 0

        while moved_col < delta_col or moved_row < delta_row:
            decision_col = (1 + 2 * moved_col) * delta_row
            decision_row = (1 + 2 * moved_row) * delta_col

            if decision_col == decision_row:
                # The segment crosses a grid corner. Check both cells that
                # touch that corner before entering the diagonal cell.
                side_a = (row, col + step_col)
                side_b = (row + step_row, col)
                if not self.grid_map.is_walkable(side_a):
                    return False
                if not self.grid_map.is_walkable(side_b):
                    return False

                col += step_col
                row += step_row
                moved_col += 1
                moved_row += 1
            elif decision_col < decision_row:
                col += step_col
                moved_col += 1
            else:
                row += step_row
                moved_row += 1

            if not self.grid_map.is_walkable((row, col)):
                return False

        return True

    def smooth_path(self, path: List[Coord]) -> List[Coord]:
        """Remove unnecessary turning cells without crossing obstacles.

        For a walkable input path, the first and last cells are preserved.
        This method is available to callers that want a simplified polyline.
        The distance matrix/cache deliberately retain the original A* cell-by-cell path,
        because the Pygame animation advances one grid cell at a time.
        """
        if not path:
            return []
        if any(not self.grid_map.is_walkable(cell) for cell in path):
            return []
        if len(path) <= 2:
            return path[:]

        smoothed = [path[0]]
        current_index = 0

        while current_index < len(path) - 1:
            # Start from the farthest remaining cell and move backward until
            # a collision-free direct segment is found.
            next_index = len(path) - 1
            while next_index > current_index + 1:
                if self._has_line_of_sight(path[current_index], path[next_index]):
                    break
                next_index -= 1

            smoothed.append(path[next_index])
            current_index = next_index

        return smoothed

    def build_distance_matrix(self) -> List[List[float]]:
        """Build the symmetric obstacle-aware distance matrix for all nodes.

        Node order is supplied by GridMap.get_all_nodes(): depot first,
        followed by waypoints. The cache stores directed paths for every
        ordered pair, with each path containing every traversed grid cell.
        """
        nodes = self.grid_map.get_all_nodes()
        node_count = len(nodes)

        dist_matrix = [[0.0 for _ in range(node_count)] for _ in range(node_count)]
        self.path_cache.clear()

        for i in range(node_count):
            self.path_cache[(i, i)] = [nodes[i]]

        # The movement model is undirected, so calculate each pair once and
        # store the reverse path for the opposite direction.
        for i in range(node_count):
            for j in range(i + 1, node_count):
                path, cost = self.find_path(nodes[i], nodes[j])

                dist_matrix[i][j] = cost
                dist_matrix[j][i] = cost
                self.path_cache[(i, j)] = path
                self.path_cache[(j, i)] = path[::-1] if path else []

        return dist_matrix


if __name__ == "__main__":
    # Quick smoke test; requires the completed environment.py module.
    sample_map = GridMap(10, 10)
    pathfinder = AStarPathfinder(sample_map)
    test_path, test_cost = pathfinder.find_path((0, 0), (5, 5))
    print("Path:", test_path)
    print("Cost:", test_cost)