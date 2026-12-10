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
        """Khởi tạo bản đồ lưới kích thước rows x cols."""
        #Khởi tạo cột và hàng
        self.rows = rows;
        self.cols = cols;
        #Khởi tạo lưới ma trận
        self.grid = [[EMPTY for _ in range(cols)] for _ in range(rows)]
        #khởi tạo các giá trị toạ độ
        self.depot = None
        self.waypoints = []
        pass
    def is_within_bounds(self, pos: Coord) -> bool:
        """Kiểm tra tọa độ (r, c) có nằm trong phạm vi bản đồ không."""
        r, c = pos;
        self.rows = len(self.grid)
        self.cols = len(self.grid[0]) if self.rows > 0 else 0
        if 0 <= r < self.rows and 0 <= c < self.cols:
            return True;
        else:
            return False;
        pass
    def is_walkable(self, pos: Coord) -> bool:
        """Kiểm tra ô (r, c) có hợp lệ và không phải chướng ngại vật không."""
        r, c = pos;
        if not self.is_within_bounds((r, c)):
            return False;
        if self.grid[r][c] == OBSTACLE:
            return False;
        return True;
        pass

    def toggle_obstacle(self, pos: Coord) -> None:
        """Thêm hoặc xóa chướng ngại vật tại ô (r, c) khi người dùng click chuột."""
        r, c = pos;
        if not self.is_within_bounds((r, c)):
            return;
        if self.grid[r][c] == DEPOT or self.grid[r][c] == WAYPOINT:
            return;
        if self.grid[r][c] == OBSTACLE:
            self.grid[r][c] = EMPTY;
        else:
            self.grid[r][c] = OBSTACLE; 
        pass

    def set_depot(self, pos: Coord) -> None:
        """Đặt vị trí trạm xuất phát (Depot) của UAV."""
        r, c = pos;
        if not self.is_within_bounds((r, c)):
            return;
        if self.grid[r][c] == OBSTACLE:
            return;
        # Xóa depot cũ nếu có
        if self.depot is not None:
            old_r, old_c = self.depot;
            self.grid[old_r][old_c] = EMPTY;
        self.depot = pos;
        self.grid[r][c] = DEPOT;
        pass

    def add_waypoint(self, pos: Coord) -> None:
        """Thêm một điểm nhiệm vụ mới cho UAV bay qua."""
        r, c = pos;
        if not self.is_within_bounds((r, c)):
            return;
        if self.grid[r][c] == OBSTACLE or self.grid[r][c] == DEPOT:
            return;
        if pos not in self.waypoints:
            self.waypoints.append(pos);
            self.grid[r][c] = WAYPOINT;
        pass

    def get_all_nodes(self) -> List[Coord]:
        """
        Trả về danh sách tất cả các điểm cần duyệt theo thứ tự:
        Index 0 là Depot, từ Index 1 trở đi là các Waypoints.
        """
        pass
    def load_sample_map(self, map_type: str = "medium") -> None:
        """Tạo sẵn một số bản đồ mẫu (easy, medium, maze) để test nhanh."""
        # TODO (TV1): Khởi tạo sẵn vật cản, depot và 6-10 waypoints mẫu
        pass

    def save_to_file(self, filepath: str) -> None:
        """Lưu cấu hình bản đồ ra file JSON."""
        # TODO (TV1): Lưu rows, cols, depot, waypoints, danh sách tọa độ vật cản
        pass

    def load_from_file(self, filepath: str) -> None:
        """Đọc cấu hình bản đồ từ file JSON."""
        # TODO (TV1): Đọc file JSON và khôi phục lại self.grid
        pass


if __name__ == "__main__":
    # Khu vực test độc lập của Thành viên 1
    env = GridMap(20, 20)
    env.load_sample_map("medium")
    print("Danh sách nút (Depot + Waypoints):", env.get_all_nodes())