"""
visualization.py
=================
Bo ve Pygame dung chung cho ca 4+ kich ban, mo phong lai phong cach hinh Fig.5-10 cua
bai bao goc (quy dao net dut mau rieng cho tung robot, marker dich hinh tron+mui ten,
robot ve dang tam giac co huong). Ho tro chay HEADLESS (khong can man hinh that) de
sinh anh tu dong dua vao bai bao.
"""
import os
from typing import List, Optional, Sequence, Tuple

import numpy as np

PALETTE = [
    (0, 122, 204),   # xanh duong
    (214, 69, 65),    # do
    (60, 160, 90),    # xanh la
    (230, 159, 0),    # cam
    (140, 90, 200),   # tim
    (0, 170, 170),    # xanh ngoc
]

BG = (247, 246, 242)
GRID = (225, 224, 218)
TEXT = (60, 58, 54)
OBSTACLE_FILL = (170, 170, 170)
OBSTACLE_EDGE = (110, 110, 110)
NOISE_DOT = (200, 40, 40)


def init_pygame(headless: bool = False):
    if headless:
        os.environ.setdefault("SDL_VIDEODRIVER", "dummy")
    import pygame
    pygame.init()
    return pygame


class World:
    """Quy doi met <-> pixel theo mot khung nhin the gioi co dinh [xmin,xmax]x[ymin,ymax]."""

    def __init__(self, xlim: Tuple[float, float], ylim: Tuple[float, float],
                 screen_size: Tuple[int, int] = (900, 900), margin_px: int = 60):
        self.xlim, self.ylim = xlim, ylim
        self.w, self.h = screen_size
        self.margin = margin_px
        span_x = xlim[1] - xlim[0]
        span_y = ylim[1] - ylim[0]
        self.scale = min((self.w - 2 * margin_px) / span_x, (self.h - 2 * margin_px) / span_y)

    def to_px(self, x, y):
        px = self.margin + (x - self.xlim[0]) * self.scale
        py = self.h - (self.margin + (y - self.ylim[0]) * self.scale)
        return int(px), int(py)

    def len_px(self, meters):
        return max(1, int(meters * self.scale))


class Renderer:
    def __init__(self, world: World, m: int, title: str = "NMPC Simulation",
                 headless: bool = False, trail_every: int = 2):
        self.pg = init_pygame(headless)
        self.world = world
        self.m = m
        self.headless = headless
        self.screen = self.pg.display.set_mode((world.w, world.h))
        self.pg.display.set_caption(title)
        self.font = self.pg.font.SysFont("dejavusans", 16)
        self.font_small = self.pg.font.SysFont("dejavusans", 13)
        self.trails: List[List[Tuple[int, int]]] = [[] for _ in range(m)]
        self.trail_every = trail_every
        self._frame = 0

    def color(self, i):
        return PALETTE[i % len(PALETTE)]

    def _draw_grid(self):
        pg, s, w = self.pg, self.screen, self.world
        step = 0.5
        x = np.ceil(w.xlim[0] / step) * step
        while x <= w.xlim[1]:
            x0, y0 = w.to_px(x, w.ylim[0])
            x1, y1 = w.to_px(x, w.ylim[1])
            pg.draw.line(s, GRID, (x0, y0), (x1, y1), 1)
            x += step
        y = np.ceil(w.ylim[0] / step) * step
        while y <= w.ylim[1]:
            x0, y0 = w.to_px(w.xlim[0], y)
            x1, y1 = w.to_px(w.xlim[1], y)
            pg.draw.line(s, GRID, (x0, y0), (x1, y1), 1)
            y += step

    def _draw_obstacles(self, obstacles: Sequence[Tuple[float, float, float]]):
        pg, s, w = self.pg, self.screen, self.world
        for (ox, oy, orad) in obstacles:
            cx, cy = w.to_px(ox, oy)
            r = w.len_px(orad)
            pg.draw.circle(s, OBSTACLE_FILL, (cx, cy), r)
            pg.draw.circle(s, OBSTACLE_EDGE, (cx, cy), r, 2)

    def _draw_goal(self, i, gx, gy, gth):
        pg, s, w = self.pg, self.screen, self.world
        col = self.color(i)
        cx, cy = w.to_px(gx, gy)
        pg.draw.circle(s, col, (cx, cy), 9, 2)
        L = 22
        ex = cx + L * np.cos(-gth)
        ey = cy + L * np.sin(-gth)
        pg.draw.line(s, col, (cx, cy), (ex, ey), 3)

    def _draw_robot(self, i, x, y, th):
        pg, s, w = self.pg, self.screen, self.world
        col = self.color(i)
        cx, cy = w.to_px(x, y)
        body_r = w.len_px(0.16)
        pg.draw.circle(s, col, (cx, cy), body_r)
        pg.draw.circle(s, (30, 30, 30), (cx, cy), body_r, 2)
        # mui ten huong
        tip = (cx + (body_r + 14) * np.cos(-th), cy + (body_r + 14) * np.sin(-th))
        pg.draw.line(s, (30, 30, 30), (cx, cy), tip, 3)
        label = self.font_small.render(f"R{i+1}", True, (255, 255, 255))
        s.blit(label, (cx - label.get_width() // 2, cy - label.get_height() // 2))

    def _draw_trail(self, i):
        if len(self.trails[i]) < 2:
            return
        pg, s = self.pg, self.screen
        col = self.color(i)
        pts = self.trails[i]
        # net dut: ve xen ke doan co/khong
        for k in range(0, len(pts) - 1, 1):
            if (k // 3) % 2 == 0:
                pg.draw.line(s, col, pts[k], pts[k + 1], 2)

    def draw_frame(self, X_true_flat, goals_flat, obstacles=(), t=0.0, k=0,
                    X_meas_flat=None, extra_lines=None, paused=False):
        pg, s, w = self.pg, self.screen, self.world
        s.fill(BG)
        self._draw_grid()
        self._draw_obstacles(obstacles)

        for i in range(self.m):
            self._draw_goal(i, goals_flat[3 * i], goals_flat[3 * i + 1], goals_flat[3 * i + 2])

        # --- GLOBAL COSTMAP, PATH VÀ ĐIỂM LOOKAHEAD TỪ A* ---
        import inspect
        frame_caller = inspect.currentframe().f_back
        if 'sim' in frame_caller.f_locals:
            sim = frame_caller.f_locals['sim']
            
            # 1. Vẽ nền Global Costmap (Trường thế Voronoi)
            if hasattr(sim, 'global_costmap') and hasattr(sim, 'global_planner'):
                overlay = self.pg.Surface((w.w, w.h), self.pg.SRCALPHA)
                cmap = sim.global_costmap
                res = sim.global_planner.grid_res
                offset = sim.global_planner.offset
                rows, cols = cmap.shape
                
                for r in range(rows):
                    for c in range(cols):
                        cost = cmap[r, c]
                        if cost > 0:
                            # Chuyển đổi từ index mảng sang tọa độ thực tế (meters)
                            cell_x = (c * res) - offset
                            cell_y = (r * res) - offset
                            
                            # Chuyển đổi sang pixel trên Pygame
                            px_tl, py_tl = w.to_px(cell_x - res/2, cell_y + res/2)
                            l_px = w.len_px(res)
                            
                            if np.isinf(cost):
                                fill_col = (150, 50, 50, 100) # Đỏ nhạt cho vùng va chạm cứng
                            else:
                                # Nhân hệ số để làm nổi bật các gradient của Voronoi
                                intensity = min(255, int(cost * 150)) 
                                fill_col = (200, 150, 0, intensity) # Vàng rực cho sườn dốc
                                
                            pg.draw.rect(overlay, fill_col, (px_tl, py_tl, l_px, l_px))
                            
                s.blit(overlay, (0,0)) # Dán lớp costmap lên màn hình

            # 2. Vẽ Quỹ đạo và Điểm Lookahead
            if hasattr(sim, 'local_tracker'):
                for i in range(self.m):
                    col = self.color(i)
                    
                    # Vẽ đường xương sống Voronoi (Global Path)
                    path = sim.local_tracker.world_paths[i]
                    if len(path) > 1:
                        pts = [w.to_px(px, py) for (px, py) in path]
                        pg.draw.lines(s, col, False, pts, 2)
                        
                    # Vẽ củ cà rốt Lookahead (Hình chữ thập)
                    subgoal = sim.local_tracker.vis_subgoals[i]
                    if subgoal is not None:
                        sgx, sgy = w.to_px(subgoal[0], subgoal[1])
                        pg.draw.circle(s, col, (sgx, sgy), 8, 2)
                        pg.draw.line(s, col, (sgx - 10, sgy), (sgx + 10, sgy), 2)
                        pg.draw.line(s, col, (sgx, sgy - 10), (sgx, sgy + 10), 2)
        # -----------------------------------------------------------
        self._frame += 1
        for i in range(self.m):
            x, y, th = X_true_flat[3 * i: 3 * i + 3]
            if self._frame % self.trail_every == 0:
                self.trails[i].append(w.to_px(x, y))
            self._draw_trail(i)

        for i in range(self.m):
            x, y, th = X_true_flat[3 * i: 3 * i + 3]
            self._draw_robot(i, x, y, th)
            if X_meas_flat is not None:
                mx, my = X_meas_flat[3 * i], X_meas_flat[3 * i + 1]
                pg.draw.circle(s, NOISE_DOT, w.to_px(mx, my), 3)

        hud = [f"t = {t:5.2f} s   step = {k}"]
        if paused:
            hud.append("[PAUSED - SPACE de tiep tuc]")
        if extra_lines:
            hud += list(extra_lines)
        for idx, line in enumerate(hud):
            surf = self.font.render(line, True, TEXT)
            s.blit(surf, (10, 8 + idx * 20))

        pg.display.flip()

    def handle_events(self):
        """Tra ve (quit, toggled_pause). Bo qua neu headless (khong co event that)."""
        quit_ = False
        toggle_pause = False
        if self.headless:
            return quit_, toggle_pause
        for event in self.pg.event.get():
            if event.type == self.pg.QUIT:
                quit_ = True
            elif event.type == self.pg.KEYDOWN:
                if event.key == self.pg.K_ESCAPE:
                    quit_ = True
                elif event.key == self.pg.K_SPACE:
                    toggle_pause = True
        return quit_, toggle_pause

    def save_screenshot(self, path):
        os.makedirs(os.path.dirname(path), exist_ok=True)
        self.pg.image.save(self.screen, path)

    def tick(self, fps=30):
        if not self.headless:
            self.pg.time.Clock().tick(fps)

    def quit(self):
        self.pg.quit()