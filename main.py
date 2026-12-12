import math
import sys
from typing import List, Optional, Tuple

import pygame

from environment import Coord, DEPOT, EMPTY, GridMap, OBSTACLE, WAYPOINT
from pathfinder import AStarPathfinder
from pso_uav import DiscretePSOUAV, tour_length

# Cấu hình kích thước giao diện
CELL_SIZE = 24
GRID_ROWS = 25
GRID_COLS = 25
SIDEBAR_WIDTH = 340
WINDOW_WIDTH = GRID_COLS * CELL_SIZE + SIDEBAR_WIDTH
WINDOW_HEIGHT = GRID_ROWS * CELL_SIZE
FPS = 60

# Bảng màu RGB
COLOR_BG = (30, 30, 36)
COLOR_GRID = (55, 55, 65)
COLOR_OBSTACLE = (200, 72, 72)
COLOR_OBSTACLE_EDGE = (235, 110, 110)
COLOR_DEPOT = (46, 204, 113)
COLOR_WAYPOINT = (52, 152, 219)
COLOR_WAYPOINT_EDGE = (150, 210, 255)
COLOR_PATH = (255, 214, 10)
COLOR_PATH_BOLD = (255, 90, 90)
COLOR_PARTICLE = (120, 170, 255)
COLOR_UAV = (255, 255, 255)
COLOR_TRAIL = (80, 255, 170)
COLOR_TEXT = (232, 232, 236)
COLOR_MUTED = (160, 165, 175)
COLOR_PANEL = (38, 40, 48)
COLOR_PANEL_BORDER = (70, 74, 86)
COLOR_OK = (90, 220, 140)
COLOR_WARN = (255, 170, 90)
COLOR_BTN = (58, 62, 72)
COLOR_BTN_HOVER = (78, 84, 98)


class UAVSimulationApp:
    def __init__(self):
        pygame.init()
        pygame.display.set_caption("Mô phỏng lập quỹ đạo UAV né vật cản (A* + Discrete PSO)")
        self.screen = pygame.display.set_mode((WINDOW_WIDTH, WINDOW_HEIGHT))
        self.clock = pygame.time.Clock()
        self.font = pygame.font.SysFont("consolas", 17)
        self.font_small = pygame.font.SysFont("consolas", 15)
        self.font_big = pygame.font.SysFont("consolas", 20, bold=True)

        # Khởi tạo các module lõi
        self.grid_map = GridMap(GRID_ROWS, GRID_COLS)
        self.grid_map.load_sample_map("medium")
        self.pathfinder = AStarPathfinder(self.grid_map)
        self.pso: Optional[DiscretePSOUAV] = None

        # Trạng thái mô phỏng / tối ưu
        self.best_tour: List[int] = []
        self.full_flight_path: List[Coord] = []  # Danh sách tọa độ từng ô UAV sẽ bay qua
        self.best_cost: float = float("inf")
        self.uav_step_index: int = 0
        self.uav_progress: float = 0.0          # nội suy mượt giữa các ô
        self.is_simulating: bool = False         # UAV đang bay
        self.is_optimizing: bool = False         # PSO đang chạy
        self.optimization_done: bool = False
        self.status_message: str = "San sang. SPACE: chay/tam dung | Chuot trai: vat can | Chuot phai: waypoint"
        self.status_color = COLOR_MUTED

        # Điều khiển chuột
        self.mouse_dragging = False
        self.drag_paint_value: Optional[int] = None  # OBSTACLE hoặc EMPTY
        self.hover_cell: Optional[Coord] = None

        # Tham số PSO (có thể chỉnh nhanh)
        self.pso_particles = 28
        self.pso_max_iter = 220

        # Cache hiển thị
        self._trail: List[Tuple[float, float]] = []

    # ------------------------------------------------------------------
    # Tiện ích tọa độ
    # ------------------------------------------------------------------
    def _cell_center(self, pos: Coord) -> Tuple[float, float]:
        r, c = pos
        return (c * CELL_SIZE + CELL_SIZE / 2, r * CELL_SIZE + CELL_SIZE / 2)

    def _screen_to_cell(self, mx: int, my: int) -> Optional[Coord]:
        if mx < 0 or my < 0 or mx >= GRID_COLS * CELL_SIZE or my >= GRID_ROWS * CELL_SIZE:
            return None
        col = mx // CELL_SIZE
        row = my // CELL_SIZE
        return (row, col)

    # ------------------------------------------------------------------
    # Tương tác
    # ------------------------------------------------------------------
    def handle_events(self) -> bool:
        """Xử lý tương tác chuột (đặt vật cản/waypoint) và bàn phím."""
        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                return False

            if event.type == pygame.MOUSEMOTION:
                self.hover_cell = self._screen_to_cell(*event.pos)
                if self.mouse_dragging and event.buttons[0]:
                    cell = self._screen_to_cell(*event.pos)
                    if cell is not None:
                        self._paint_obstacle(cell, self.drag_paint_value)

            if event.type == pygame.MOUSEBUTTONDOWN:
                mx, my = pygame.mouse.get_pos()
                cell = self._screen_to_cell(mx, my)
                if cell is None:
                    continue

                if event.button == 1:  # Chuột trái: Vẽ/xóa vật cản
                    self.mouse_dragging = True
                    current = self.grid_map.grid[cell[0]][cell[1]]
                    self.drag_paint_value = EMPTY if current == OBSTACLE else OBSTACLE
                    self._paint_obstacle(cell, self.drag_paint_value)

                elif event.button == 3:  # Chuột phải: Thêm/xóa điểm nhiệm vụ
                    self._toggle_waypoint(cell)

                elif event.button == 2:  # Chuột giữa: đặt Depot (tiện ích)
                    self._set_depot(cell)

            if event.type == pygame.MOUSEBUTTONUP:
                if event.button == 1:
                    self.mouse_dragging = False
                    self.drag_paint_value = None

            if event.type == pygame.KEYDOWN:
                if event.key == pygame.K_SPACE:
                    self._toggle_run_pause()
                elif event.key == pygame.K_r:
                    self._reset_map()
                elif event.key == pygame.K_c:
                    self._clear_obstacles()
                elif event.key == pygame.K_s:
                    self._run_optimization_fresh()
                elif event.key == pygame.K_ESCAPE:
                    return False

        return True

    def _invalidate_solution(self, msg: str = "Ban do da thay doi. Nhan SPACE de toi uu lai."):
        self.pso = None
        self.best_tour = []
        self.full_flight_path = []
        self.best_cost = float("inf")
        self.uav_step_index = 0
        self.uav_progress = 0.0
        self.is_simulating = False
        self.is_optimizing = False
        self.optimization_done = False
        self._trail = []
        self.status_message = msg
        self.status_color = COLOR_WARN

    def _paint_obstacle(self, cell: Coord, value: Optional[int]) -> None:
        if value is None or not self.grid_map.is_within_bounds(cell):
            return
        r, c = cell
        if (r, c) == self.grid_map.depot or (r, c) in self.grid_map.waypoints:
            return
        if value == OBSTACLE and self.grid_map.grid[r][c] != OBSTACLE:
            self.grid_map.grid[r][c] = OBSTACLE
            self._invalidate_solution()
        elif value == EMPTY and self.grid_map.grid[r][c] == OBSTACLE:
            self.grid_map.grid[r][c] = EMPTY
            self._invalidate_solution()

    def _toggle_waypoint(self, cell: Coord) -> None:
        self.grid_map.add_waypoint(cell)
        self._invalidate_solution("Da cap nhat waypoint. Nhan SPACE de toi uu lai.")

    def _set_depot(self, cell: Coord) -> None:
        self.grid_map.set_depot(cell)
        self._invalidate_solution("Da dat lai Depot. Nhan SPACE de toi uu lai.")

    def _clear_obstacles(self) -> None:
        changed = False
        for r in range(self.grid_map.rows):
            for c in range(self.grid_map.cols):
                if self.grid_map.grid[r][c] == OBSTACLE:
                    self.grid_map.grid[r][c] = EMPTY
                    changed = True
        if changed:
            self._invalidate_solution("Da xoa vat can. Nhan SPACE de toi uu lai.")
        else:
            self.status_message = "Khong co vat can de xoa."
            self.status_color = COLOR_MUTED

    def _reset_map(self) -> None:
        self.grid_map = GridMap(GRID_ROWS, GRID_COLS)
        self.grid_map.load_sample_map("medium")
        self.pathfinder = AStarPathfinder(self.grid_map)
        self._invalidate_solution("Da reset ban do mau. Nhan SPACE de chay PSO.")

    def _toggle_run_pause(self) -> None:
        nodes = self.grid_map.get_all_nodes()
        if len(nodes) < 2:
            self.status_message = "Can it nhat 1 depot + 1 waypoint de toi uu."
            self.status_color = COLOR_WARN
            return

        # Nếu đã có lời giải và đang bay -> pause/resume bay
        if self.optimization_done and self.full_flight_path:
            self.is_simulating = not self.is_simulating
            self.status_message = "UAV dang bay..." if self.is_simulating else "Tam dung UAV."
            self.status_color = COLOR_OK if self.is_simulating else COLOR_MUTED
            return

        # Nếu đang tối ưu -> pause/resume tối ưu
        if self.pso is not None and not self.optimization_done:
            self.is_optimizing = not self.is_optimizing
            self.status_message = "Dang toi uu PSO..." if self.is_optimizing else "Tam dung toi uu PSO."
            self.status_color = COLOR_OK if self.is_optimizing else COLOR_MUTED
            return

        # Chưa có PSO -> chạy mới
        self._run_optimization_fresh()

    def _run_optimization_fresh(self) -> None:
        nodes = self.grid_map.get_all_nodes()
        if len(nodes) < 2:
            self.status_message = "Can it nhat 1 depot + 1 waypoint (chuot phai)."
            self.status_color = COLOR_WARN
            return

        self.pathfinder = AStarPathfinder(self.grid_map)
        self.status_message = "Dang tinh ma tran A*..."
        self.status_color = COLOR_WARN
        self._draw_frame()  # phản hồi tức thì
        pygame.display.flip()

        dist_matrix = self.pathfinder.build_distance_matrix()
        unreachable = sum(1 for i in range(len(nodes)) for j in range(len(nodes)) if i != j and math.isinf(dist_matrix[i][j]))
        if unreachable > 0:
            # vẫn cho chạy, nhưng cảnh báo
            self.status_message = f"Co cap waypoint khong toi duoc ({unreachable} cap). Hay sua vat can."
            self.status_color = COLOR_WARN

        self.pso = DiscretePSOUAV(
            dist_matrix,
            num_particles=self.pso_particles,
            max_iter=self.pso_max_iter,
            w=0.72,
            c1=1.4,
            c2=1.6,
        )
        self.best_tour = self.pso.gbest_tour[:]
        self.best_cost = self.pso.gbest_cost
        self.full_flight_path = self._build_full_path(self.best_tour)
        self.uav_step_index = 0
        self.uav_progress = 0.0
        self._trail = []
        self.is_optimizing = True
        self.optimization_done = False
        self.is_simulating = False
        if unreachable == 0:
            self.status_message = "Dang toi uu PSO... (SPACE de tam dung)"
            self.status_color = COLOR_OK

    def run_optimization(self) -> None:
        """Tương thích tên hàm skeleton: kích hoạt tối ưu."""
        self._run_optimization_fresh()
    # ------------------------------------------------------------------
    # Tối ưu + dựng đường bay
    # ------------------------------------------------------------------
    def _build_full_path(self, tour: List[int]) -> List[Coord]:
        """Ghép các đoạn A* theo tour thành đường bay liên tục trên lưới."""
        nodes = self.grid_map.get_all_nodes()
        if len(tour) < 2 or len(nodes) < 2:
            return []

        full: List[Coord] = []
        for i in range(len(tour)):
            a = tour[i]
            b = tour[(i + 1) % len(tour)]
            if a >= len(nodes) or b >= len(nodes):
                continue
            seg = self.pathfinder.path_cache.get((a, b))
            if seg is None:
                seg, _ = self.pathfinder.find_path(nodes[a], nodes[b])
            if not seg:
                continue
            if full and full[-1] == seg[0]:
                full.extend(seg[1:])
            else:
                full.extend(seg)

        # loại bỏ lặp liên tiếp
        compact: List[Coord] = []
        for p in full:
            if not compact or compact[-1] != p:
                compact.append(p)
        return compact

    def _tour_to_screen_points(self, tour: List[int]) -> List[Tuple[float, float]]:
        """Tạo polyline màn hình cho một tour (dùng đường A* nếu có)."""
        nodes = self.grid_map.get_all_nodes()
        if len(tour) < 2:
            return []
        pts: List[Tuple[float, float]] = []
        for i in range(len(tour)):
            a = tour[i]
            b = tour[(i + 1) % len(tour)]
            if a >= len(nodes) or b >= len(nodes):
                continue
            seg = self.pathfinder.path_cache.get((a, b))
            if seg:
                seg_pts = [self._cell_center(p) for p in seg]
            else:
                seg_pts = [self._cell_center(nodes[a]), self._cell_center(nodes[b])]
            if pts and seg_pts:
                pts.extend(seg_pts[1:])
            else:
                pts.extend(seg_pts)
        return pts

    def _step_optimization(self) -> None:
        """Tiến PSO từng vòng để người dùng thấy quá trình hội tụ."""
        if not self.is_optimizing or self.pso is None:
            return

        # chạy vài bước / frame cho đỡ chậm
        steps_per_frame = 2
        for _ in range(steps_per_frame):
            if self.pso.iteration >= self.pso.max_iter:
                break
            self.pso.step()
            self.best_tour = self.pso.gbest_tour[:]
            self.best_cost = self.pso.gbest_cost
            self.full_flight_path = self._build_full_path(self.best_tour)

        if self.pso.iteration >= self.pso.max_iter:
            self.is_optimizing = False
            self.optimization_done = True
            # chỉ tự bay khi có đường hợp lệ
            if len(self.full_flight_path) >= 2 and math.isfinite(self.best_cost):
                self.is_simulating = True
                self.uav_step_index = 0
                self.uav_progress = 0.0
                self._trail = [self._cell_center(self.full_flight_path[0])]
                self.status_message = "Toi uu xong. UAV dang bay theo lo trinh gBest."
                self.status_color = COLOR_OK
            else:
                self.is_simulating = False
                self.status_message = "Khong tim duoc lo trinh hop le. Hay kiem tra vat can/waypoint."
                self.status_color = COLOR_WARN

    # ------------------------------------------------------------------
    # Vẽ
    # ------------------------------------------------------------------
    def draw_grid(self) -> None:
        """Vẽ hệ thống ô lưới, chướng ngại vật, Depot và các điểm Waypoints."""
        grid_px_w = GRID_COLS * CELL_SIZE
        grid_px_h = GRID_ROWS * CELL_SIZE

        # nền lưới
        pygame.draw.rect(self.screen, (24, 24, 30), (0, 0, grid_px_w, grid_px_h))

        # hover cell
        if self.hover_cell and self.grid_map.is_within_bounds(self.hover_cell):
            hr, hc = self.hover_cell
            rect = pygame.Rect(hc * CELL_SIZE, hr * CELL_SIZE, CELL_SIZE, CELL_SIZE)
            pygame.draw.rect(self.screen, (52, 56, 68), rect)

        # ô
        for r in range(self.grid_map.rows):
            for c in range(self.grid_map.cols):
                cell = self.grid_map.grid[r][c]
                x = c * CELL_SIZE
                y = r * CELL_SIZE
                rect = pygame.Rect(x, y, CELL_SIZE, CELL_SIZE)

                if cell == OBSTACLE:
                    pygame.draw.rect(self.screen, COLOR_OBSTACLE, rect.inflate(-2, -2))
                    pygame.draw.rect(self.screen, COLOR_OBSTACLE_EDGE, rect.inflate(-2, -2), 1)
                    # dấu X nhỏ cho dễ nhìn
                    pygame.draw.line(self.screen, (120, 35, 35), (x + 5, y + 5), (x + CELL_SIZE - 5, y + CELL_SIZE - 5), 1)
                    pygame.draw.line(self.screen, (120, 35, 35), (x + CELL_SIZE - 5, y + 5), (x + 5, y + CELL_SIZE - 5), 1)

                elif cell == DEPOT:
                    pygame.draw.rect(self.screen, (26, 90, 55), rect.inflate(-2, -2), border_radius=5)
                    pygame.draw.rect(self.screen, COLOR_DEPOT, rect.inflate(-6, -6), border_radius=4)
                    self._draw_centered_text("D", rect.center, self.font_small, (10, 30, 18))

                elif cell == WAYPOINT:
                    pygame.draw.rect(self.screen, (25, 55, 95), rect.inflate(-2, -2), border_radius=5)
                    pygame.draw.circle(self.screen, COLOR_WAYPOINT, rect.center, CELL_SIZE // 2 - 4)
                    pygame.draw.circle(self.screen, COLOR_WAYPOINT_EDGE, rect.center, CELL_SIZE // 2 - 4, 1)
                    # số thứ tự waypoint
                    idx = self._waypoint_index((r, c))
                    if idx > 0:
                        self._draw_centered_text(str(idx), rect.center, self.font_small, (235, 245, 255))

        # lưới
        for x in range(0, grid_px_w + 1, CELL_SIZE):
            pygame.draw.line(self.screen, COLOR_GRID, (x, 0), (x, grid_px_h))
        for y in range(0, grid_px_h + 1, CELL_SIZE):
            pygame.draw.line(self.screen, COLOR_GRID, (0, y), (grid_px_w, y))

        # viền khu vực bản đồ
        pygame.draw.rect(self.screen, COLOR_PANEL_BORDER, (0, 0, grid_px_w, grid_px_h), 2)

    def _waypoint_index(self, pos: Coord) -> int:
        try:
            return self.grid_map.waypoints.index(pos) + 1
        except ValueError:
            return -1

    def _draw_centered_text(self, text: str, center: Tuple[int, int], font, color) -> None:
        surf = font.render(text, True, color)
        rect = surf.get_rect(center=center)
        self.screen.blit(surf, rect)

    def draw_paths_and_uav(self) -> None:
        """Vẽ đường bay tối ưu và hoạt ảnh UAV di chuyển dọc theo quỹ đạo."""
        # Vẽ các hạt (candidate tours) mờ khi đang tối ưu
        if self.pso is not None and self.is_optimizing:
            self._draw_particle_paths()

        # Vẽ đường gBest hiện tại
        if self.best_tour and len(self.grid_map.get_all_nodes()) >= 2:
            pts = self._tour_to_screen_points(self.best_tour)
            if len(pts) >= 2:
                # bóng
                pygame.draw.lines(self.screen, (120, 50, 30), False, pts, 5)
                color = COLOR_PATH_BOLD if self.optimization_done else COLOR_PATH
                pygame.draw.lines(self.screen, color, False, pts, 3)
                # chấm hướng
                self._draw_direction_markers(pts, color)

        # Vẽ vệt bay (trail)
        if len(self._trail) >= 2:
            pygame.draw.lines(self.screen, COLOR_TRAIL, False, self._trail, 3)

        # Vẽ UAV
        if self.full_flight_path:
            self._draw_uav()

    def _draw_particle_paths(self) -> None:
        # vẽ tối đa 12 hạt để đỡ rối
        particles = self.pso.particles[:12] if self.pso else []
        for i, tour in enumerate(particles):
            if tour == self.best_tour:
                continue
            pts = self._tour_to_screen_points(tour)
            if len(pts) < 2:
                continue
            alpha = 55
            surf = pygame.Surface((GRID_COLS * CELL_SIZE, GRID_ROWS * CELL_SIZE), pygame.SRCALPHA)
            pygame.draw.lines(surf, (*COLOR_PARTICLE, alpha), False, pts, 1)
            self.screen.blit(surf, (0, 0))

    def _draw_direction_markers(self, pts: List[Tuple[float, float]], color) -> None:
        if len(pts) < 2:
            return
        # đánh dấu nhỏ theo quãng đường
        step = max(40, len(pts) // 12)
        for i in range(step, len(pts), step):
            p1 = pts[i - 1]
            p2 = pts[i]
            dx = p2[0] - p1[0]
            dy = p2[1] - p1[1]
            ang = math.atan2(dy, dx)
            size = 5
            left = (p2[0] - size * math.cos(ang - 0.6), p2[1] - size * math.sin(ang - 0.6))
            right = (p2[0] - size * math.cos(ang + 0.6), p2[1] - size * math.sin(ang + 0.6))
            pygame.draw.line(self.screen, color, p2, left, 2)
            pygame.draw.line(self.screen, color, p2, right, 2)

    def _uav_position(self) -> Tuple[Tuple[float, float], float]:
        """Trả về (vị trí, góc hướng radian)."""
        path = self.full_flight_path
        if not path:
            depot = self.grid_map.depot
            return (self._cell_center(depot) if depot else (CELL_SIZE / 2, CELL_SIZE / 2), 0.0)
        if len(path) == 1:
            return (self._cell_center(path[0]), 0.0)

        idx = min(self.uav_step_index, len(path) - 2)
        p0 = self._cell_center(path[idx])
        p1 = self._cell_center(path[idx + 1])
        t = max(0.0, min(1.0, self.uav_progress))
        x = p0[0] + (p1[0] - p0[0]) * t
        y = p0[1] + (p1[1] - p0[1]) * t
        angle = math.atan2(p1[1] - p0[1], p1[0] - p0[0])
        return (x, y), angle

    def _draw_uav(self) -> None:
        (x, y), angle = self._uav_position()
        # tam giác có hướng
        size = 9
        nose = (x + math.cos(angle) * size, y + math.sin(angle) * size)
        left = (x + math.cos(angle + 2.5) * size * 0.8, y + math.sin(angle + 2.5) * size * 0.8)
        right = (x + math.cos(angle - 2.5) * size * 0.8, y + math.sin(angle - 2.5) * size * 0.8)
        tail = (x - math.cos(angle) * size * 0.45, y - math.sin(angle) * size * 0.45)

        # bóng
        pygame.draw.polygon(self.screen, (20, 20, 20), [nose, left, tail, right])
        pygame.draw.polygon(self.screen, COLOR_UAV, [nose, left, tail, right])
        pygame.draw.polygon(self.screen, (255, 180, 80), [nose, left, tail, right], 2)
        # tâm
        pygame.draw.circle(self.screen, (255, 220, 120), (int(x), int(y)), 2)

    # ------------------------------------------------------------------
    # Sidebar / HUD
    # ------------------------------------------------------------------
    def draw_sidebar(self) -> None:
        """Vẽ bảng thông số điều khiển bên phải màn hình."""
        x0 = GRID_COLS * CELL_SIZE
        rect = pygame.Rect(x0, 0, SIDEBAR_WIDTH, WINDOW_HEIGHT)
        pygame.draw.rect(self.screen, COLOR_PANEL, rect)
        pygame.draw.line(self.screen, COLOR_PANEL_BORDER, (x0, 0), (x0, WINDOW_HEIGHT), 2)

        pad = x0 + 16
        y = 16

        title = self.font_big.render("UAV PSO SIMULATION", True, (255, 224, 120))
        self.screen.blit(title, (pad, y))
        y += 30
        sub = self.font_small.render("A* + Discrete PSO", True, COLOR_MUTED)
        self.screen.blit(sub, (pad, y))
        y += 28

        self._draw_divider(pad, y)
        y += 14

        nodes = self.grid_map.get_all_nodes()
        obstacles = sum(1 for r in range(self.grid_map.rows) for c in range(self.grid_map.cols) if self.grid_map.grid[r][c] == OBSTACLE)
        iter_now = self.pso.iteration if self.pso else 0
        iter_max = self.pso.max_iter if self.pso else self.pso_max_iter
        phase = self._phase_text()

        stats = [
            ("Trang thai", phase),
            ("Vong lap", f"{iter_now} / {iter_max}"),
            ("Tong quang duong", f"{self.best_cost:.2f}" if math.isfinite(self.best_cost) else "--"),
            ("So waypoint", str(max(0, len(nodes) - 1))),
            ("So vat can", str(obstacles)),
            ("Depot", str(self.grid_map.depot) if self.grid_map.depot else "--"),
        ]

        for label, value in stats:
            label_s = self.font_small.render(label, True, COLOR_MUTED)
            value_s = self.font.render(str(value), True, COLOR_TEXT)
            self.screen.blit(label_s, (pad, y))
            self.screen.blit(value_s, (pad, y + 18))
            y += 44

        self._draw_divider(pad, y)
        y += 12

        # status
        status_label = self.font_small.render("Thong bao:", True, COLOR_MUTED)
        self.screen.blit(status_label, (pad, y))
        y += 20
        y = self._draw_wrapped_text(self.status_message, pad, y, SIDEBAR_WIDTH - 32, self.font_small, self.status_color, line_h=18)
        y += 10

        self._draw_divider(pad, y)
        y += 12

        help_lines = [
            "HUONG DAN",
            "Chuot trai: ve / xoa vat can",
            "Chuot phai: them / xoa waypoint",
            "Chuot giua: dat lai depot",
            "SPACE: chay / tam dung",
            "S: chay toi uu lai tu dau",
            "R: reset ban do mau",
            "C: xoa toan bo vat can",
            "ESC: thoat",
        ]
        for i, line in enumerate(help_lines):
            color = (255, 224, 120) if i == 0 else COLOR_MUTED
            font = self.font if i == 0 else self.font_small
            surf = font.render(line, True, color)
            self.screen.blit(surf, (pad, y))
            y += 24 if i == 0 else 20

        # legend
        y = WINDOW_HEIGHT - 118
        self._draw_divider(pad, y)
        y += 10
        legend = [
            (COLOR_DEPOT, "Depot"),
            (COLOR_WAYPOINT, "Waypoint"),
            (COLOR_OBSTACLE, "Vat can"),
            (COLOR_PATH_BOLD, "gBest path"),
        ]
        for color, name in legend:
            pygame.draw.rect(self.screen, color, (pad, y + 2, 12, 12), border_radius=2)
            txt = self.font_small.render(name, True, COLOR_MUTED)
            self.screen.blit(txt, (pad + 20, y))
            y += 20

    def _draw_divider(self, x: int, y: int) -> None:
        pygame.draw.line(self.screen, COLOR_PANEL_BORDER, (x, y), (WINDOW_WIDTH - 16, y), 1)

    def _phase_text(self) -> str:
        if self.is_optimizing:
            return "Dang toi uu PSO"
        if self.is_simulating:
            return "UAV dang bay"
        if self.optimization_done:
            return "Hoan tat"
        if self.pso is not None:
            return "Tam dung toi uu"
        return "San sang"

    def _draw_wrapped_text(self, text: str, x: int, y: int, max_w: int, font, color, line_h: int = 18) -> int:
        words = text.split(" ")
        line = ""
        for word in words:
            test = (line + " " + word).strip()
            if font.size(test)[0] <= max_w:
                line = test
            else:
                if line:
                    self.screen.blit(font.render(line, True, color), (x, y))
                    y += line_h
                line = word
        if line:
            self.screen.blit(font.render(line, True, color), (x, y))
            y += line_h
        return y

    # ------------------------------------------------------------------
    # Cập nhật animation
    # ------------------------------------------------------------------
    def _update_uav(self) -> None:
        if not self.is_simulating or len(self.full_flight_path) < 2:
            return

        speed = 0.12  # ô / frame (mượt)
        self.uav_progress += speed
        while self.uav_progress >= 1.0 and self.uav_step_index < len(self.full_flight_path) - 2:
            self.uav_progress -= 1.0
            self.uav_step_index += 1

        # lưu trail
        pos, _ = self._uav_position()
        if not self._trail or math.hypot(pos[0] - self._trail[-1][0], pos[1] - self._trail[-1][1]) >= 1.5:
            self._trail.append(pos)
            if len(self._trail) > 2000:
                self._trail = self._trail[-2000:]

        # hoàn thành 1 vòng
        if self.uav_step_index >= len(self.full_flight_path) - 2 and self.uav_progress >= 1.0:
            self.uav_step_index = len(self.full_flight_path) - 2
            self.uav_progress = 1.0
            # lặp lại để quan sát
            self.uav_step_index = 0
            self.uav_progress = 0.0
            self._trail = [self._cell_center(self.full_flight_path[0])]

    # ------------------------------------------------------------------
    # Vòng lặp chính
    # ------------------------------------------------------------------
    def _draw_frame(self) -> None:
        self.screen.fill(COLOR_BG)
        self.draw_grid()
        self.draw_paths_and_uav()
        self.draw_sidebar()

    def run(self) -> None:
        running = True
        while running:
            running = self.handle_events()
            self._step_optimization()
            self._update_uav()
            self._draw_frame()
            pygame.display.flip()
            self.clock.tick(FPS)

        pygame.quit()
        sys.exit()


if __name__ == "__main__":
    app = UAVSimulationApp()
    app.run()
