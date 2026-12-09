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
        # TODO (TV2): Cài đặt công thức Octile hoặc Euclidean
        pass

    def get_neighbors(self, pos: Coord) -> List[Tuple[Coord, float]]:
        """
        Trả về danh sách các ô lân cận đi được kèm chi phí di chuyển:
        - Đi ngang/dọc: chi phí = 1.0
        - Đi chéo: chi phí = sqrt(2) ≈ 1.414 (cần kiểm tra chống cắt góc vật cản)
        """
        # TODO (TV2): Duyệt 8 hướng xung quanh pos, gọi self.grid_map.is_walkable()
        pass

    def find_path(self, start: Coord, goal: Coord) -> Tuple[List[Coord], float]:
        """
        Tìm đường đi ngắn nhất từ start đến goal bằng A*.
        Returns:
            - path: Danh sách tọa độ [(r0, c0), (r1, c1), ...] từ start đến goal.
                    Trả về [] nếu bị chặn hoàn toàn không có đường đi.
            - cost: Tổng độ dài đường đi (trả về float('inf') nếu không có đường).
        """
        # TODO (TV2): Cài đặt thuật toán A* sử dụng heapq (Priority Queue)
        pass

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

        # TODO (TV2): Chạy find_path() cho từng cặp (i, j), lưu vào dist_matrix và self.path_cache
        return dist_matrix


if __name__ == "__main__":
    # Khu vực test độc lập của Thành viên 2
    env = GridMap(20, 20)
    pf = AStarPathfinder(env)
    path, cost = pf.find_path((0, 0), (5, 5))
    print(f"Chi phí: {cost}, Đường đi: {path}")
