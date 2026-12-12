"""Interactive Pygame editor for JSON grid maps."""

import argparse
import ctypes
import math
import sys
from pathlib import Path
from typing import Dict, Optional, Tuple

import pygame

from environment import DEPOT, EMPTY, OBSTACLE, WAYPOINT, Coord, GridMap


MAPS_DIR = Path(__file__).resolve().parent / "maps"
MIN_CELL_SIZE = 16
MAX_CELL_SIZE = 50
TOOLBAR_WIDTH = 260
HEADER_HEIGHT = 56
GRID_LINE_COLOR = (190, 196, 205)
CANVAS_COLOR = (238, 241, 245)
PANEL_COLOR = (31, 36, 45)
TEXT_COLOR = (240, 243, 247)
ACCENT_COLOR = (79, 156, 245)
CELL_COLORS = {
    EMPTY: (255, 255, 255),
    OBSTACLE: (25, 30, 38),
    DEPOT: (235, 70, 70),
    WAYPOINT: (55, 190, 115),
}
TOOLS = (
    (OBSTACLE, "Q", "Thêm Vật Cản", CELL_COLORS[OBSTACLE]),
    (WAYPOINT, "W", "Thêm Waypoint", CELL_COLORS[WAYPOINT]),
    (DEPOT, "E", "Thêm Depot", CELL_COLORS[DEPOT]),
    (EMPTY, "R", "Xoá Ô", CELL_COLORS[EMPTY]),
)


def _set_dpi_awareness() -> None:
    if sys.platform == "win32":
        ctypes.windll.user32.SetProcessDPIAware()
def _map_path(name: str) -> Path:
    path = Path(name)
    if path.name != name or path.suffix.lower() not in ("", ".json"):
        raise ValueError("Tên bản đồ phải là tên file JSON trong thư mục maps/.")
    filename = path.name if path.suffix else f"{path.name}.json"
    return MAPS_DIR / filename
class MapEditor:
    def __init__(
        self,
        rows: int = 10,
        cols: int = 10,
        name: str = "map",
        cell_size: Optional[int] = None,
        load_name: Optional[str] = None,
    ):
        self.map_path = _map_path(load_name or name)
        if load_name is None:
            self.grid_map = GridMap(rows, cols)
        else:
            self.grid_map = GridMap()
            self.grid_map.load_from_file(str(self.map_path))

        if cell_size is not None and cell_size < 1:
            raise ValueError("cell_size phải lớn hơn 0.")

        self.requested_cell_size = cell_size
        self.cell_size = MIN_CELL_SIZE
        self.grid_width = 0
        self.grid_height = 0
        self.window_width = 0
        self.window_height = 0
        self.view_rect = pygame.Rect(0, 0, 0, 0)
        self.active_tool = OBSTACLE
        self.status = f"Ban do: {self.map_path.name}"
        self.space_down = False
        self.is_panning = False
        self.pan_start = (0, 0)
        self.pan_offset_start = (0, 0)
        self.pan_offset = (0, 0)
        self.last_drag_cell = None
        self.tool_buttons: Dict[int, pygame.Rect] = {}
        self.save_button = pygame.Rect(0, 0, 0, 0)

    def _configure_view(self, screen_width: int, screen_height: int) -> None:
        if self.requested_cell_size is None:
            available_width = max(
                MIN_CELL_SIZE,
                screen_width - TOOLBAR_WIDTH,
            )
            available_height = max(
                MIN_CELL_SIZE,
                screen_height - HEADER_HEIGHT,
            )
            cell_size = min(
                available_width // self.grid_map.cols,
                available_height // self.grid_map.rows,
            )
        else:
            cell_size = self.requested_cell_size
        self.cell_size = min(MAX_CELL_SIZE, max(MIN_CELL_SIZE, cell_size))

        self.grid_width = self.grid_map.cols * self.cell_size
        self.grid_height = self.grid_map.rows * self.cell_size
        self.window_width = max(
            TOOLBAR_WIDTH + MIN_CELL_SIZE,
            min(screen_width, self.grid_width + TOOLBAR_WIDTH),
        )
        self.window_height = max(
            min(460, screen_height),
            min(screen_height, self.grid_height + HEADER_HEIGHT),
        )
        self.view_rect = pygame.Rect(
            0,
            HEADER_HEIGHT,
            self.window_width - TOOLBAR_WIDTH,
            self.window_height - HEADER_HEIGHT,
        )

    def _grid_origin(self) -> Tuple[int, int]:
        origin_x = max(0, (self.view_rect.width - self.grid_width) // 2)
        origin_y = max(0, (self.view_rect.height - self.grid_height) // 2)
        return (
            origin_x + self.pan_offset[0],
            HEADER_HEIGHT + origin_y + self.pan_offset[1],
        )

    def _cell_at(self, mouse_pos: Tuple[int, int]) -> Optional[Coord]:
        if not self.view_rect.collidepoint(mouse_pos):
            return None
        origin_x, origin_y = self._grid_origin()
        col = (mouse_pos[0] - origin_x) // self.cell_size
        row = (mouse_pos[1] - origin_y) // self.cell_size
        pos = (row, col)
        return pos if self.grid_map.is_within_bounds(pos) else None

    def _paint_cell(self, pos: Coord) -> None:
        row, col = pos
        current = self.grid_map.grid[row][col]

        if self.active_tool == EMPTY:
            self.grid_map.clear_cell(pos)
        elif self.active_tool == OBSTACLE:
            if current == DEPOT:
                self.status = "Khong the ghi de len Depot."
                return
            if current == WAYPOINT:
                self.grid_map.clear_cell(pos)
            if self.grid_map.grid[row][col] == EMPTY:
                self.grid_map.toggle_obstacle(pos)
        elif self.active_tool == WAYPOINT:
            if current == OBSTACLE:
                self.status = "Hay xoa vat can truoc khi dat Waypoint."
                return
            self.grid_map.add_waypoint(pos)
        elif self.active_tool == DEPOT:
            if current == OBSTACLE:
                self.status = "Hay xoa vat can truoc khi dat Depot."
                return
            self.grid_map.set_depot(pos)

    def save_map(self) -> Path:
        self.grid_map.save_to_file(str(self.map_path))
        return self.map_path

    def _draw_grid(self, screen) -> None:
        origin_x, origin_y = self._grid_origin()
        self.view_rect = pygame.Rect(
            0,
            HEADER_HEIGHT,
            self.window_width - TOOLBAR_WIDTH,
            self.window_height - HEADER_HEIGHT,
        )
        screen.set_clip(self.view_rect)

        first_col = max(0, (self.view_rect.left - origin_x) // self.cell_size)
        last_col = min(
            self.grid_map.cols,
            math.ceil((self.view_rect.right - origin_x) / self.cell_size),
        )
        first_row = max(0, (self.view_rect.top - origin_y) // self.cell_size)
        last_row = min(
            self.grid_map.rows,
            math.ceil((self.view_rect.bottom - origin_y) / self.cell_size),
        )

        for row in range(first_row, last_row):
            for col in range(first_col, last_col):
                rect = pygame.Rect(
                    origin_x + col * self.cell_size,
                    origin_y + row * self.cell_size,
                    self.cell_size,
                    self.cell_size,
                )
                pygame.draw.rect(screen, CELL_COLORS[self.grid_map.grid[row][col]], rect)
                pygame.draw.rect(screen, GRID_LINE_COLOR, rect, 1)

        screen.set_clip(None)

    def _draw_toolbar(self, screen, font) -> None:
        toolbar_x = self.window_width - TOOLBAR_WIDTH
        pygame.draw.rect(
            screen,
            PANEL_COLOR,
            (toolbar_x, 0, TOOLBAR_WIDTH, self.window_height),
        )
        title = font.render("CONG CU", True, TEXT_COLOR)
        screen.blit(title, (toolbar_x + 18, 18))

        self.tool_buttons.clear()
        for index, (tool, shortcut, label, color) in enumerate(TOOLS):
            rect = pygame.Rect(
                toolbar_x + 16,
                58 + index * 52,
                TOOLBAR_WIDTH - 32,
                42,
            )
            self.tool_buttons[tool] = rect
            pygame.draw.rect(screen, color, rect, border_radius=6)
            border = ACCENT_COLOR if self.active_tool == tool else GRID_LINE_COLOR
            pygame.draw.rect(screen, border, rect, 2, border_radius=6)
            text_color = (25, 30, 38) if tool == EMPTY else TEXT_COLOR
            label_surface = font.render(f"{shortcut}  {label}", True, text_color)
            screen.blit(label_surface, (rect.x + 12, rect.y + 11))

        self.save_button = pygame.Rect(
            toolbar_x + 16,
            58 + len(TOOLS) * 52 + 12,
            TOOLBAR_WIDTH - 32,
            42,
        )
        pygame.draw.rect(screen, ACCENT_COLOR, self.save_button, border_radius=6)
        save_label = font.render("Luu JSON  Ctrl+S", True, TEXT_COLOR)
        screen.blit(save_label, (self.save_button.x + 12, self.save_button.y + 11))

        instructions = (
            f"{self.grid_map.rows} hang x {self.grid_map.cols} cot",
            f"Cell: {self.cell_size}px (16-40)",
            "Space + keo chuot trai: pan",
            self.status,
        )
        line_y = self.save_button.bottom + 22
        for text in instructions:
            words = text.split()
            wrapped_lines = []
            current_line = ""
            for word in words:
                candidate = f"{current_line} {word}".strip()
                if current_line and font.size(candidate)[0] > TOOLBAR_WIDTH - 32:
                    wrapped_lines.append(current_line)
                    current_line = word
                else:
                    current_line = candidate
            if current_line:
                wrapped_lines.append(current_line)
            for wrapped_line in wrapped_lines:
                rendered = font.render(wrapped_line, True, TEXT_COLOR)
                screen.blit(rendered, (toolbar_x + 16, line_y))
                line_y += 23
            line_y += 3

    def _select_tool(self, tool: int) -> None:
        self.active_tool = tool
        label = next(label for value, _, label, _ in TOOLS if value == tool)
        self.status = f"Da chon cong cu {label}."

    def _draw_header(self, screen, font) -> None:
        pygame.draw.rect(screen, PANEL_COLOR, (0, 0, self.window_width, HEADER_HEIGHT))
        title = font.render(
            f"JSON MAP EDITOR  |  {self.map_path.name}",
            True,
            TEXT_COLOR,
        )
        screen.blit(title, (18, 18))

    def _save_with_status(self) -> None:
        try:
            saved_path = self.save_map()
        except (OSError, ValueError) as error:
            self.status = f"Khong the luu: {error}"
        else:
            self.status = f"Da luu {saved_path.name}."

    def run(self) -> None:
        _set_dpi_awareness()
        pygame.init()
        display_info = pygame.display.Info()
        screen_width = display_info.current_w or 1280
        screen_height = display_info.current_h or 800
        self._configure_view(screen_width, screen_height)
        screen = pygame.display.set_mode((self.window_width, self.window_height))
        font = pygame.font.SysFont("Arial", 16)
        pygame.display.set_caption("Pygame JSON Map Editor")
        clock = pygame.time.Clock()
        running = True

        try:
            while running:
                for event in pygame.event.get():
                    if event.type == pygame.QUIT:
                        running = False
                    elif event.type == pygame.KEYDOWN:
                        if event.key == pygame.K_ESCAPE:
                            running = False
                        elif event.key == pygame.K_SPACE:
                            self.space_down = True
                        elif event.key == pygame.K_q:
                            self._select_tool(OBSTACLE)
                        elif event.key == pygame.K_w:
                            self._select_tool(WAYPOINT)
                        elif event.key == pygame.K_e:
                            self._select_tool(DEPOT)
                        elif event.key == pygame.K_r:
                            self._select_tool(EMPTY)
                        elif (
                            event.key == pygame.K_s
                            and event.mod & pygame.KMOD_CTRL
                        ):
                            self._save_with_status()
                    elif event.type == pygame.KEYUP and event.key == pygame.K_SPACE:
                        self.space_down = False
                    elif event.type == pygame.MOUSEBUTTONDOWN:
                        if event.button != 1:
                            continue
                        if self.save_button and self.save_button.collidepoint(event.pos):
                            self._save_with_status()
                            continue
                        for tool, rect in self.tool_buttons.items():
                            if rect.collidepoint(event.pos):
                                self._select_tool(tool)
                                break
                        else:
                            cell = self._cell_at(event.pos)
                            if self.space_down:
                                self.is_panning = True
                                self.pan_start = event.pos
                                self.pan_offset_start = self.pan_offset
                            elif cell is not None:
                                self._paint_cell(cell)
                                self.last_drag_cell = cell
                    elif event.type == pygame.MOUSEBUTTONUP and event.button == 1:
                        self.is_panning = False
                        self.last_drag_cell = None
                    elif event.type == pygame.MOUSEMOTION:
                        if self.is_panning:
                            self.pan_offset = (
                                self.pan_offset_start[0] + event.pos[0] - self.pan_start[0],
                                self.pan_offset_start[1] + event.pos[1] - self.pan_start[1],
                            )
                        elif event.buttons[0] and not self.space_down:
                            cell = self._cell_at(event.pos)
                            if cell is not None and cell != self.last_drag_cell:
                                self._paint_cell(cell)
                                self.last_drag_cell = cell

                screen.fill(CANVAS_COLOR)
                self._draw_header(screen, font)
                self._draw_grid(screen)
                self._draw_toolbar(screen, font)
                pygame.display.flip()
                clock.tick(60)
        finally:
            pygame.quit()


def main() -> None:
    parser = argparse.ArgumentParser(description="Tao va sua ban do JSON bang Pygame.")
    parser.add_argument("--rows", type=int, default=10, help="So hang ban do moi.")
    parser.add_argument("--cols", type=int, default=10, help="So cot ban do moi.")
    parser.add_argument("--name", default="map", help="Ten JSON luu trong maps/.")
    parser.add_argument("--load", help="Tai ban do JSON co san trong maps/.")
    parser.add_argument(
        "--cell-size",
        type=int,
        help="Kich thuoc o tuy chinh (px); mac dinh tu can theo man hinh.",
    )
    args = parser.parse_args()
    try:
        editor = MapEditor(
            args.rows,
            args.cols,
            args.name,
            args.cell_size,
            args.load,
        )
    except (OSError, ValueError) as error:
        parser.error(str(error))
    editor.run()


if __name__ == "__main__":
    main()
