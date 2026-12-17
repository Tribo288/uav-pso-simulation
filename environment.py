import json
from pathlib import Path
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
        if rows < 1 or cols < 1:
            raise ValueError("Số hàng và số cột phải lớn hơn 0.")
        #Khởi tạo cột và hàng
        self.rows = rows;
        self.cols = cols;
        #Khởi tạo lưới ma trận
        self.grid: List[List[int]] = [[EMPTY for _ in range(cols)] for _ in range(rows)]
        #khởi tạo các giá trị toạ độ
        self.depot: Optional[Coord] = None
        self.waypoints: List[Coord] = []
        pass
    def is_within_bounds(self, pos: Coord) -> bool:
        """Kiểm tra tọa độ (r, c) có nằm trong phạm vi bản đồ không."""
        r, c = pos;
        return 0 <= r < self.rows and 0 <= c < self.cols
    def is_walkable(self, pos: Coord) -> bool:
        """Kiểm tra ô (r, c) có hợp lệ và không phải chướng ngại vật không."""
        r, c = pos;
        if not self.is_within_bounds((r, c)):
            return False;
        if self.grid[r][c] == OBSTACLE:
            return False;
        return True;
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
        if pos in self.waypoints:
            self.waypoints.remove(pos)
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

    def clear_cell(self, pos: Coord) -> None:
        """Xóa Depot, Waypoint hoặc vật cản tại một ô."""
        if not self.is_within_bounds(pos):
            return
        row, col = pos
        if self.depot == pos:
            self.depot = None
        if pos in self.waypoints:
            self.waypoints.remove(pos)
        self.grid[row][col] = EMPTY

    def _validate_state(self) -> None:
        #Kiểm tra điều kiện không âm
        if self.rows < 1 or self.cols < 1:
            raise ValueError("Số hàng và số cột phải lớn hơn 0.")
        #Kiểm tra kích thước lưới
        if len(self.grid) != self.rows or any(
            len(row) != self.cols for row in self.grid
        ):
            raise ValueError("Kích thước grid không khớp với rows và cols.")
        #Kiểm tra các ô trong lưới
        valid_cells = {EMPTY, OBSTACLE, DEPOT, WAYPOINT}
        if any(
            not isinstance(cell, int)
            or isinstance(cell, bool)
            or cell not in valid_cells
            for row in self.grid
            for cell in row
        ):
            raise ValueError("Grid chứa trạng thái ô không hợp lệ.")
        #Kiểm tra tọa độ Depot và Waypoints
        def is_valid_coord(pos: Coord) -> bool:
            return (
                isinstance(pos, tuple)
                and len(pos) == 2
                and all(isinstance(part, int) and not isinstance(part, bool) for part in pos)
                and self.is_within_bounds(pos)
            )
        for pos in self.waypoints:
            if not is_valid_coord(pos):
                raise ValueError(f"Waypoint nằm ngoài bản đồ: {pos}.")
        if len(set(self.waypoints)) != len(self.waypoints):
            raise ValueError("Danh sách waypoints không được chứa tọa độ trùng.")
        if self.depot is not None and not is_valid_coord(self.depot):
            raise ValueError(f"Depot nằm ngoài bản đồ: {self.depot}.")

        depot_cells = [
            (row, col)
            for row, values in enumerate(self.grid)
            for col, cell in enumerate(values)
            if cell == DEPOT
        ]
        waypoint_cells = {
            (row, col)
            for row, values in enumerate(self.grid)
            for col, cell in enumerate(values)
            if cell == WAYPOINT
        }
        expected_depots = [] if self.depot is None else [self.depot]
        if depot_cells != expected_depots:
            raise ValueError("Depot trong grid không khớp với trường depot.")
        if waypoint_cells != set(self.waypoints):
            raise ValueError("Waypoints trong grid không khớp với trường waypoints.")

    def get_all_nodes(self) -> List[Coord]:
        """
        Trả về danh sách tất cả các điểm cần duyệt theo thứ tự:
        Index 0 là Depot, từ Index 1 trở đi là các Waypoints.
        """
        nodes = []
        if self.depot is not None:
            nodes.append(self.depot)
        nodes.extend(self.waypoints)
        return nodes
    def load_sample_map(self, map_type: str = "medium") -> None:
        """Tạo sẵn một số bản đồ mẫu (easy, medium, maze) để test nhanh."""
        if map_type == "easy":
            self.rows = 10
            self.cols = 10
            self.grid = [[EMPTY for _ in range(self.cols)] for _ in range(self.rows)]
            self.set_depot((4, 7))
            self.add_waypoint((2, 5))           
            self.add_waypoint((5, 2))           
            self.add_waypoint((8, 9))
            self.toggle_obstacle((4, 4))
            self.toggle_obstacle((4, 3))
            self.toggle_obstacle((7, 3))
            self.toggle_obstacle((7, 4))
            self.toggle_obstacle((8, 3))
            self.toggle_obstacle((8, 4))
            self.toggle_obstacle((2, 6))
            self.toggle_obstacle((3, 6))
            self.toggle_obstacle((7, 7))
            self.toggle_obstacle((7, 8))
            self.toggle_obstacle((5, 9))
            self.toggle_obstacle((6, 9))
        elif map_type == "medium":
            self.rows = 10
            self.cols = 10
            self.grid = [[EMPTY for _ in range(self.cols)] for _ in range(self.rows)]
            self.set_depot((6, 3))
            self.add_waypoint((3, 7))
            self.add_waypoint((8, 7))
            self.toggle_obstacle((0, 4))
            self.toggle_obstacle((0, 5))
            self.toggle_obstacle((0, 6))
            self.toggle_obstacle((1, 3))
            self.toggle_obstacle((1, 4))
            self.toggle_obstacle((2, 3))
            self.toggle_obstacle((2, 6))
            self.toggle_obstacle((2, 7))
            self.toggle_obstacle((2, 8))
            self.toggle_obstacle((3, 3))
            self.toggle_obstacle((3, 6))
            self.toggle_obstacle((4, 1))
            self.toggle_obstacle((4, 5))
            self.toggle_obstacle((4, 6))
            self.toggle_obstacle((4, 7))
            self.toggle_obstacle((4, 8))
            self.toggle_obstacle((5, 1))
            self.toggle_obstacle((5, 2))
            self.toggle_obstacle((5, 5))
            self.toggle_obstacle((6, 6))
            self.toggle_obstacle((7, 6))
            self.toggle_obstacle((8, 1))
            self.toggle_obstacle((8, 2))
            self.toggle_obstacle((8, 4))
            self.toggle_obstacle((8, 5))
        elif map_type == "maze":
            self.rows = 15
            self.cols = 15
            self.grid = [[EMPTY for _ in range(self.cols)] for _ in range(self.rows)]
            self.set_depot((1, 1))
            self.add_waypoint((13, 13))
        # TODO (TV1): Khởi tạo sẵn vật cản, depot và 6-10 waypoints mẫu
        pass

    def save_to_file(self, filepath: str) -> None:
        """Lưu bản đồ dưới dạng JSON, mỗi hàng của grid nằm trên một dòng."""
        self._validate_state()
        destination = Path(filepath)
        destination.parent.mkdir(parents=True, exist_ok=True)

        depot_json = json.dumps(self.depot)
        waypoints_json = json.dumps(self.waypoints)
        lines = [
            "{",
            f'  "rows": {self.rows},',
            f'  "cols": {self.cols},',
            f'  "depot": {depot_json},',
            f'  "waypoints": {waypoints_json},',
            '  "grid": [',
        ]
        for index, row in enumerate(self.grid):
            comma = "," if index < self.rows - 1 else ""
            lines.append(f"    {json.dumps(row)}{comma}")
        lines.extend(["  ]", "}"])
        destination.write_text("\n".join(lines) + "\n", encoding="utf-8")

    def load_from_file(self, filepath: str) -> None:
        """Đọc và kiểm tra bản đồ JSON trước khi thay thế trạng thái hiện tại."""
        with Path(filepath).open("r", encoding="utf-8") as map_file:
            data = json.load(map_file)
        if not isinstance(data, dict):
            raise ValueError("Tệp bản đồ phải chứa một JSON object.")

        required_fields = {"rows", "cols", "depot", "waypoints", "grid"}
        missing_fields = required_fields - data.keys()
        if missing_fields:
            raise ValueError(
                f"Thiếu trường trong tệp bản đồ: {', '.join(sorted(missing_fields))}."
            )

        rows = data["rows"]
        cols = data["cols"]
        if (
            not isinstance(rows, int)
            or isinstance(rows, bool)
            or rows < 1
            or not isinstance(cols, int)
            or isinstance(cols, bool)
            or cols < 1
        ):
            raise ValueError("rows và cols phải là số nguyên dương.")

        def parse_coord(value: object, field: str, allow_none: bool = False) -> Optional[Coord]:
            if allow_none and value is None:
                return None
            if (
                not isinstance(value, list)
                or len(value) != 2
                or any(not isinstance(part, int) or isinstance(part, bool) for part in value)
            ):
                raise ValueError(f"{field} phải là [row, col] hợp lệ.")
            row, col = value
            if not (0 <= row < rows and 0 <= col < cols):
                raise ValueError(f"{field} nằm ngoài kích thước bản đồ.")
            return row, col

        depot = parse_coord(data["depot"], "depot", allow_none=True)
        waypoint_data = data["waypoints"]
        if not isinstance(waypoint_data, list):
            raise ValueError("waypoints phải là một danh sách.")
        waypoints = []
        for index, waypoint in enumerate(waypoint_data):
            parsed = parse_coord(waypoint, f"waypoints[{index}]")
            if parsed is None:
                raise ValueError(f"waypoints[{index}] không được là null.")
            waypoints.append(parsed)

        grid_data = data["grid"]
        if (
            not isinstance(grid_data, list)
            or len(grid_data) != rows
            or any(not isinstance(row, list) or len(row) != cols for row in grid_data)
        ):
            raise ValueError("Kích thước grid không khớp với rows và cols.")
        if any(
            not isinstance(cell, int)
            or isinstance(cell, bool)
            or cell not in {EMPTY, OBSTACLE, DEPOT, WAYPOINT}
            for row in grid_data
            for cell in row
        ):
            raise ValueError("Grid chứa trạng thái ô không hợp lệ.")

        loaded_map = GridMap(rows, cols)
        loaded_map.grid = grid_data
        loaded_map.depot = depot
        loaded_map.waypoints = waypoints
        loaded_map._validate_state()

        self.rows = loaded_map.rows
        self.cols = loaded_map.cols
        self.grid = loaded_map.grid
        self.depot = loaded_map.depot
        self.waypoints = loaded_map.waypoints


if __name__ == "__main__":
    # Khu vực test độc lập của Thành viên 1
    env = GridMap(20, 20)
    #env.load_sample_map("medium")
    map_name = "map.json"
    map_path = Path(__file__).resolve().parent / "maps" / map_name
    env.load_from_file(str(map_path))
    print("Danh sách nút (Depot + Waypoints):", env.get_all_nodes())