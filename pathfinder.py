import heapq
import math
from typing import List, Tuple, Dict, Optional
from environment import GridMap, Coord


class AStarPathfinder:
    def __init__(self, grid_map: GridMap):
        """
        Nhận đối tượng GridMap từ Thành viên 1 để truy vấn vật cản.
        """
        self.grid_map: GridMap = grid_map
        # Lưu cache đường đi chi tiết giữa cặp chỉ số node (i, j) -> List[Coord]
        self.path_cache: Dict[Tuple[int, int], List[Coord]] = {}

    def heuristic(self, a: Coord, b: Coord) -> float:
        """Tính khoảng cách ước lượng (Octile distance cho phép đi chéo 8 hướng)."""
        dx = abs(a[0] - b[0])
        dy = abs(a[1] - b[1])
        return (dx + dy) + (math.sqrt(2) - 2) * min(dx, dy)

    def get_neighbors(self, pos: Coord) -> List[Tuple[Coord, float]]:
        """
        Trả về danh sách các ô lân cận đi được kèm chi phí di chuyển:
        - Đi ngang/dọc: chi phí = 1.0
        - Đi chéo: chi phí = sqrt(2) ≈ 1.414 (cần kiểm tra chống cắt góc vật cản)
        """
        r, c = pos
        result: List[Tuple[Coord, float]] = []
        straights = [(-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0)]
        diagonals = [(-1, -1, math.sqrt(2)), (-1, 1, math.sqrt(2)), (1, -1, math.sqrt(2)), (1, 1, math.sqrt(2))]

        walkable_straight = {}
        for dr, dc, cost in straights:
            np_ = (r + dr, c + dc)
            ok = self.grid_map.is_walkable(np_)
            walkable_straight[(dr, dc)] = ok
            if ok:
                result.append((np_, cost))

        for dr, dc, cost in diagonals:
            np_ = (r + dr, c + dc)
            if not self.grid_map.is_walkable(np_):
                continue
            # chống cắt góc: cả hai ô kề trực giao phải đi được
            if not walkable_straight.get((dr, 0), False):
                continue
            if not walkable_straight.get((0, dc), False):
                continue
            result.append((np_, cost))
        return result

    def find_path(self, start: Coord, goal: Coord) -> Tuple[List[Coord], float]:
        """
        Tìm đường đi ngắn nhất từ start đến goal bằng A*.
        Returns:
            - path: Danh sách tọa độ [(r0, c0), (r1, c1), ...] từ start đến goal.
                    Trả về [] nếu bị chặn hoàn toàn không có đường đi.
            - cost: Tổng độ dài đường đi (trả về float('inf') nếu không có đường).
        """
        if not self.grid_map.is_walkable(start) or not self.grid_map.is_walkable(goal):
            return [], float("inf")
        if start == goal:
            return [start], 0.0

        open_heap: List[Tuple[float, float, Coord]] = []
        heapq.heappush(open_heap, (self.heuristic(start, goal), 0.0, start))
        came_from: Dict[Coord, Optional[Coord]] = {start: None}
        g_score: Dict[Coord, float] = {start: 0.0}
        closed = set()

        while open_heap:
            _, g, current = heapq.heappop(open_heap)
            if current in closed:
                continue
            if g > g_score.get(current, float("inf")) + 1e-9:
                continue
            if current == goal:
                return self._reconstruct_path(came_from, goal), g
            closed.add(current)

            for nb, move_cost in self.get_neighbors(current):
                tentative = g + move_cost
                if tentative + 1e-9 < g_score.get(nb, float("inf")):
                    g_score[nb] = tentative
                    came_from[nb] = current
                    f = tentative + self.heuristic(nb, goal)
                    heapq.heappush(open_heap, (f, tentative, nb))

        return [], float("inf")

    def _reconstruct_path(self, came_from: Dict[Coord, Optional[Coord]], goal: Coord) -> List[Coord]:
        path = [goal]
        cur = goal
        while came_from.get(cur) is not None:
            cur = came_from[cur]  # type: ignore[assignment]
            path.append(cur)
        path.reverse()
        return path

    def smooth_path(self, path: List[Coord]) -> List[Coord]:
        """
        (Tùy chọn nâng cao) Làm mượt đường đi bằng cách bỏ các điểm ngoặt trung gian
        nếu đường thẳng nối trực tiếp không chạm vật cản.
        """
        # TODO (TV2): Cài đặt thuật toán kiểm tra Line-of-Sight
        return path

    def build_distance_matrix(self) -> List[List[float]]:
        """
        Tính ma trận khoảng cách thực tế N x N giữa tất cả các điểm trong grid_map.get_all_nodes().
        Đồng thời lưu đường đi chi tiết vào self.path_cache[(i, j)].
        Returns:
            - dist_matrix: Ma trận 2D kích thước N x N chứa độ dài đường né vật cản.
        """
        nodes = self.grid_map.get_all_nodes()
        n = len(nodes)
        dist_matrix = [[0.0] * n for _ in range(n)]
        self.path_cache.clear()

        for i in range(n):
            for j in range(n):
                if i == j:
                    dist_matrix[i][j] = 0.0
                    self.path_cache[(i, j)] = [nodes[i]]
                    continue
                path, cost = self.find_path(nodes[i], nodes[j])
                dist_matrix[i][j] = cost
                self.path_cache[(i, j)] = path
        return dist_matrix


if __name__ == "__main__":
    # Khu vực test độc lập của Thành viên 2
    env = GridMap(20, 20)
    pf = AStarPathfinder(env)
    path, cost = pf.find_path((0, 0), (5, 5))
    print(f"Chi phí: {cost}, Đường đi: {path}")
