import pygame
import sys
from typing import List, Tuple
from environment import GridMap, EMPTY, OBSTACLE, DEPOT, WAYPOINT, Coord
from pathfinder import AStarPathfinder
from pso_uav import DiscretePSOUAV

# Cấu hình kích thước giao diện
CELL_SIZE = 24
GRID_ROWS = 25
GRID_COLS = 25
SIDEBAR_WIDTH = 300
WINDOW_WIDTH = GRID_COLS * CELL_SIZE + SIDEBAR_WIDTH
WINDOW_HEIGHT = GRID_ROWS * CELL_SIZE

# Bảng màu RGB
COLOR_BG = (30, 30, 36)
COLOR_GRID = (55, 55, 65)
COLOR_OBSTACLE = (200, 60, 60)
COLOR_DEPOT = (46, 204, 113)
COLOR_WAYPOINT = (52, 152, 219)
COLOR_PATH = (241, 196, 15)
COLOR_UAV = (255, 255, 255)
COLOR_TEXT = (230, 230, 230)


class UAVSimulationApp:
    def __init__(self):
        pygame.init()
        self.screen = pygame.display.set_mode((WINDOW_WIDTH, WINDOW_HEIGHT))
        pygame.display.set_caption("Mô phỏng lập quỹ đạo UAV né vật cản (A* + Discrete PSO)")
        self.clock = pygame.time.Clock()
        self.font = pygame.font.SysFont("Arial", 16)

        # Khởi tạo các module lõi
        self.grid_map = GridMap(GRID_ROWS, GRID_COLS)
        self.grid_map.load_sample_map("medium")
        self.pathfinder = AStarPathfinder(self.grid_map)

        # Trạng thái mô phỏng
        self.best_tour: List[int] = []
        self.full_flight_path: List[Coord] = []  # Danh sách tọa độ từng ô UAV sẽ bay qua
        self.best_cost: float = 0.0
        self.uav_step_index: int = 0
        self.is_simulating: bool = False

    def handle_events(self) -> bool:
        """Xử lý tương tác chuột (đặt vật cản/waypoint) và bàn phím."""
        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                return False

            if event.type == pygame.MOUSEBUTTONDOWN:
                mx, my = pygame.mouse.get_pos()
                if mx < GRID_COLS * CELL_SIZE:
                    col, row = mx // CELL_SIZE, my // CELL_SIZE
                    if event.button == 1:  # Chuột trái: Vẽ/xóa vật cản
                        self.grid_map.toggle_obstacle((row, col))
                    elif event.button == 3:  # Chuột phải: Thêm điểm nhiệm vụ
                        self.grid_map.add_waypoint((row, col))

            if event.type == pygame.KEYDOWN:
                if event.key == pygame.K_SPACE:
                    self.run_optimization()
                elif event.key == pygame.K_r:
                    self.grid_map = GridMap(GRID_ROWS, GRID_COLS)
                    self.pathfinder = AStarPathfinder(self.grid_map)
                    self.full_flight_path.clear()

        return True

    def run_optimization(self) -> None:
        """Kích hoạt luồng tính toán: A* xây ma trận -> PSO tìm thứ tự -> Ghép đường bay."""
        # TODO (TV4):
        # 1. Gọi dist_matrix = self.pathfinder.build_distance_matrix()
        # 2. Khởi tạo DiscretePSOUAV(dist_matrix) và gọi .solve()
        # 3. Ghép nối các đoạn đường từ self.pathfinder.path_cache thành self.full_flight_path
        # 4. Đặt self.is_simulating = True và self.uav_step_index = 0
        pass

    def draw_grid(self) -> None:
        """Vẽ hệ thống ô lưới, chướng ngại vật, Depot và các điểm Waypoints."""
        # TODO (TV4): Duyệt qua self.grid_map.grid và vẽ các hình chữ nhật tương ứng
        pass

    def draw_paths_and_uav(self) -> None:
        """Vẽ đường bay tối ưu và hoạt ảnh UAV di chuyển dọc theo quỹ đạo."""
        # TODO (TV4): Vẽ đường nối các tọa độ trong self.full_flight_path và vẽ icon UAV tại uav_step_index
        pass

    def draw_sidebar(self) -> None:
        """Vẽ bảng thông số điều khiển bên phải màn hình."""
        # TODO (TV4): Hiển thị hướng dẫn phím tắt, tổng quãng đường, số waypoints
        pass

    def run(self) -> None:
        running = True
        while running:
            running = self.handle_events()
            self.screen.fill(COLOR_BG)

            self.draw_grid()
            self.draw_paths_and_uav()
            self.draw_sidebar()

            pygame.display.flip()
            self.clock.tick(30)

        pygame.quit()
        sys.exit()


if __name__ == "__main__":
    app = UAVSimulationApp()
    app.run()