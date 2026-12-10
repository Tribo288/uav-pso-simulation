import json
from typing import List, Tuple, Optional

# Hằng số quy ước trạng thái ô trên lưới
EMPTY = 0
OBSTACLE = 1
DEPOT = 2
WAYPOINT = 3

Coord = Tuple[int, int]  # Kiểu dữ liệu tọa độ (row, col) hoặc (y, x)


class GridMap:
    def __init__(self, rows: int = 30, cols: int = 30):
        """
        Khởi tạo bản đồ lưới kích thước rows x cols.
        """
        self.rows = rows
        self.cols = cols
        self.grid: List[List[int]] = [[EMPTY for _ in range(cols)] for _ in range(rows)]
        self.depot: Optional[Coord] = None
        self.waypoints: List[Coord] = []
    def is_within_bounds(self, pos: Coord) -> bool:
        """Kiểm tra tọa độ (r, c) có nằm trong phạm vi bản đồ không."""
        r, c = pos
        return 0 <= r < self.rows and 0 <= c < self.cols

    def is_walkable(self, pos: Coord) -> bool:
        """Kiểm tra ô (r, c) có hợp lệ và không phải chướng ngại vật không."""
        return self.is_within_bounds(pos) and self.grid[pos[0]][pos[1]] != OBSTACLE

    def _clear_cell(self, pos: Coord) -> None:
        r, c = pos
        if self.depot == pos:
            self.depot = None
        if pos in self.waypoints:
            self.waypoints.remove(pos)
        self.grid[r][c] = EMPTY

    def toggle_obstacle(self, pos: Coord) -> None:
        """Thêm hoặc xóa chướng ngại vật tại ô (r, c) khi người dùng click chuột."""
        if not self.is_within_bounds(pos):
            return
        r, c = pos
        if pos == self.depot or pos in self.waypoints:
            return
        self.grid[r][c] = EMPTY if self.grid[r][c] == OBSTACLE else OBSTACLE

    def set_depot(self, pos: Coord) -> None:
        """Đặt vị trí trạm xuất phát (Depot) của UAV."""
        if not self.is_within_bounds(pos):
            return
        # Xóa depot cũ
        if self.depot is not None and self.is_within_bounds(self.depot):
            old_r, old_c = self.depot
            if self.grid[old_r][old_c] == DEPOT:
                self.grid[old_r][old_c] = EMPTY
        # Nếu vị trí mới đang là waypoint thì gỡ waypoint
        if pos in self.waypoints:
            self.waypoints.remove(pos)
        # Nếu vị trí mới là vật cản thì dọn vật cản
        r, c = pos
        self.grid[r][c] = DEPOT
        self.depot = pos

    def add_waypoint(self, pos: Coord) -> None:
        """Thêm một điểm nhiệm vụ mới cho UAV bay qua."""
        if not self.is_within_bounds(pos):
            return
        if pos == self.depot:
            return
        r, c = pos
        if self.grid[r][c] == OBSTACLE:
            self.grid[r][c] = EMPTY
        if pos in self.waypoints:
            self.waypoints.remove(pos)
            self.grid[r][c] = EMPTY
            return
        self.waypoints.append(pos)
        self.grid[r][c] = WAYPOINT

    def get_all_nodes(self) -> List[Coord]:
        """
        Trả về danh sách tất cả các điểm cần duyệt theo thứ tự:
        Index 0 là Depot, từ Index 1 trở đi là các Waypoints.
        """
        nodes: List[Coord] = []
        if self.depot is not None:
            nodes.append(self.depot)
        nodes.extend(self.waypoints)
        return nodes

    def load_sample_map(self, map_type: str = "medium") -> None:
        """Tạo sẵn một số bản đồ mẫu (easy, medium, maze) để test nhanh."""
        self.grid = [[EMPTY for _ in range(self.cols)] for _ in range(self.rows)]
        self.depot = None
        self.waypoints = []

        def block(r1, c1, r2, c2):
            for r in range(max(0, r1), min(self.rows, r2)):
                for c in range(max(0, c1), min(self.cols, c2)):
                    self.grid[r][c] = OBSTACLE

        if map_type == "easy":
            obstacles = [(6, 6, 8, 18), (14, 4, 16, 14)]
            wps = [(2, 5), (3, 18), (10, 12), (16, 20), (20, 8), (22, 18)]
        elif map_type == "maze":
            obstacles = [(2, 4, 4, 20), (6, 1, 8, 16), (10, 6, 12, 24), (14, 1, 16, 18), (18, 6, 20, 24)]
            wps = [(1, 2), (5, 20), (9, 2), (13, 20), (17, 2), (22, 12), (23, 22)]
        else:  # medium
            obstacles = [(3, 4, 9, 6), (3, 14, 5, 22), (8, 9, 10, 18), (12, 2, 18, 4), (13, 12, 15, 21), (18, 8, 23, 10), (20, 15, 22, 23)]
            wps = [(2, 2), (2, 20), (6, 10), (11, 20), (16, 7), (16, 22), (22, 4), (23, 18)]

        for r1, c1, r2, c2 in obstacles:
            block(r1, c1, r2, c2)

        self.set_depot((1, 1))
        for wp in wps:
            if self.is_walkable(wp) and wp != self.depot and wp not in self.waypoints:
                self.waypoints.append(wp)
                self.grid[wp[0]][wp[1]] = WAYPOINT

    def save_to_file(self, filepath: str) -> None:
        """Lưu cấu hình bản đồ ra file JSON."""
        obstacles = [(r, c) for r in range(self.rows) for c in range(self.cols) if self.grid[r][c] == OBSTACLE]
        data = {
            "rows": self.rows,
            "cols": self.cols,
            "depot": list(self.depot) if self.depot else None,
            "waypoints": [list(wp) for wp in self.waypoints],
            "obstacles": [list(o) for o in obstacles],
        }
        with open(filepath, "w", encoding="utf-8") as f:
            json.dump(data, f, ensure_ascii=False, indent=2)

    def load_from_file(self, filepath: str) -> None:
        """Đọc cấu hình bản đồ từ file JSON."""
        with open(filepath, "r", encoding="utf-8") as f:
            data = json.load(f)
        self.rows = int(data["rows"])
        self.cols = int(data["cols"])
        self.grid = [[EMPTY for _ in range(self.cols)] for _ in range(self.rows)]
        self.depot = None
        self.waypoints = []
        for r, c in data.get("obstacles", []):
            if self.is_within_bounds((r, c)):
                self.grid[r][c] = OBSTACLE
        depot = data.get("depot")
        if depot:
            self.set_depot((int(depot[0]), int(depot[1])))
        for wp in data.get("waypoints", []):
            self.add_waypoint((int(wp[0]), int(wp[1])))


if __name__ == "__main__":
    # Khu vực test độc lập của Thành viên 1
    env = GridMap(20, 20)
    env.load_sample_map("medium")
    print("Danh sách nút (Depot + Waypoints):", env.get_all_nodes())