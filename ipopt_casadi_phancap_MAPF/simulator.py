"""
simulator.py
============
Vong lap mo phong: TRANG THAI THAT cua robot (numpy, cap nhat qua PT.3/4) khac voi
TRANG THAI DO DUOC dua vao bo giai NMPC (co the bi nhieu Gaussian). 
Cau truc bam theo Kien truc Phan cap (Hierarchical Planning):
   1) Global Voronoi Planner: Chay 1 lan de tim quy dao vach san tranh vat can tinh.
   2) Local NMPC Tracker: Truot diem Lookahead doc theo quy dao vach san.
   3) Giai NMPC tap trung de tranh va cham dong va noi suy dong luc hoc.
"""
from dataclasses import dataclass
from typing import Callable, List, Optional
from enum import Enum
import numpy as np
import heapq

from nmpc_core import CentralizedNMPC, NMPCParams, pose_error_norm, unicycle_step_np

@dataclass
class NoiseConfig:
    enabled: bool = False
    std_xy: float = 0.03      
    std_theta: float = 0.05   
    seed: Optional[int] = 42

class SystemState(Enum):
    NORMAL_NMPC = 1    
    DEADLOCK_RESCUE = 2 

# =====================================================================
# TẦNG 0: GLOBAL PLANNER (A* TĨNH)
# =====================================================================
class GlobalVoronoiPlanner:
    def __init__(self, m, p, arena_size=10.0, grid_res=0.15):
        self.m = m
        self.p = p
        self.grid_res = grid_res
        self.arena_size = arena_size
        self.grid_size = int(arena_size / grid_res)
        self.offset = arena_size / 2.0  

    def get_global_costmap(self, obstacles):
        costmap = np.zeros((self.grid_size, self.grid_size))
        for r in range(self.grid_size):
            for c in range(self.grid_size):
                wx = (c * self.grid_res) - self.offset
                wy = (r * self.grid_res) - self.offset
                
                cell_cost = 0.0
                is_collision = False
                min_clearance = float('inf')
                
                for (ox, oy, orad) in obstacles:
                    dist = np.hypot(wx - ox, wy - oy)
                    min_dist = orad + self.p.r_robot - 0.05
                    if dist <= min_dist:
                        is_collision = True
                        break
                    
                    clearance = dist - (orad + self.p.r_robot)
                    if clearance < min_clearance: min_clearance = max(0.01, clearance)
                    if dist < min_dist + 0.35: cell_cost += 8.0 / (dist - min_dist + 0.01)
                        
                if is_collision:
                    costmap[r, c] = np.inf
                    continue
                costmap[r, c] += 0.05 / (min_clearance + 0.05)**2
        return costmap

    def get_nearest_free_cell(self, costmap, r, c):
        if not np.isinf(costmap[r, c]): return r, c
        rows, cols = costmap.shape
        q = [(r, c)]
        visited = set([(r, c)])
        while q:
            curr_r, curr_c = q.pop(0)
            if not np.isinf(costmap[curr_r, curr_c]): return curr_r, curr_c
            for dr, dc in [(0,1), (1,0), (0,-1), (-1,0), (1,1), (-1,1), (1,-1), (-1,-1)]:
                nr, nc = curr_r + dr, curr_c + dc
                if 0 <= nr < rows and 0 <= nc < cols and (nr, nc) not in visited:
                    visited.add((nr, nc))
                    q.append((nr, nc))
        return r, c

    def a_star(self, costmap, start, goal):
        rows, cols = costmap.shape
        open_set = []
        heapq.heappush(open_set, (0, start))
        came_from = {}
        g_score = {start: 0}
        
        while open_set:
            _, current = heapq.heappop(open_set)
            if current == goal:
                path = []
                while current in came_from:
                    path.append(current)
                    current = came_from[current]
                path.reverse()
                return path
                
            for dr, dc in [(0,1), (1,0), (0,-1), (-1,0), (1,1), (-1,1), (1,-1), (-1,-1)]:
                nr, nc = current[0] + dr, current[1] + dc
                if 0 <= nr < rows and 0 <= nc < cols:
                    if np.isinf(costmap[nr, nc]): continue
                    move_cost = np.hypot(dr, dc) * 5.0  
                    tentative_g = g_score[current] + move_cost + costmap[nr, nc]
                    if (nr, nc) not in g_score or tentative_g < g_score[(nr, nc)]:
                        came_from[(nr, nc)] = current
                        g_score[(nr, nc)] = tentative_g
                        f_score = tentative_g + np.hypot(goal[0]-nr, goal[1]-nc)
                        heapq.heappush(open_set, (f_score, (nr, nc)))
        return []

    def plan_all_robots(self, starts, goals, obstacles):
        print("\n[VISION] Đang khoi tao ban do Voronoi toan cuc...")
        costmap = self.get_global_costmap(obstacles)
        global_paths = []
        for i in range(self.m):
            sx, sy = starts[3*i], starts[3*i+1]
            gx, gy = goals[3*i], goals[3*i+1]
            
            sr, sc = int((sy + self.offset)/self.grid_res), int((sx + self.offset)/self.grid_res)
            gr, gc = int((gy + self.offset)/self.grid_res), int((gx + self.offset)/self.grid_res)
            
            sr, sc = max(0, min(self.grid_size - 1, sr)), max(0, min(self.grid_size - 1, sc))
            gr, gc = max(0, min(self.grid_size - 1, gr)), max(0, min(self.grid_size - 1, gc))
            
            sr_free, sc_free = self.get_nearest_free_cell(costmap, sr, sc)
            gr_free, gc_free = self.get_nearest_free_cell(costmap, gr, gc)
            
            path_idx = self.a_star(costmap, (sr_free, sc_free), (gr_free, gc_free))
            
            path_pts = []
            for (r, c) in path_idx:
                wx = (c * self.grid_res) - self.offset
                wy = (r * self.grid_res) - self.offset
                path_pts.append((wx, wy))
            if not path_pts: path_pts = [(sx, sy), (gx, gy)]
            global_paths.append(path_pts)
        return costmap, global_paths

# =====================================================================
# TẦNG 2: THUẬT TOÁN MAPF CỨU HỘ (Spatiotemporal Prioritized A*)
# =====================================================================
class PrioritizedMAPF:
    def __init__(self, costmap, grid_res, offset, r_robot):
        self.costmap = costmap
        self.grid_res = grid_res
        self.offset = offset
        # Margin an toàn cho robot trên lưới Voronoi
        self.margin = max(1, int((r_robot-0.05) / grid_res)) 
        self.rows, self.cols = costmap.shape

    def plan(self, starts_xy, goals_xy):
        print("\n[MAPF CORE] Kich hoat tim duong hiep dong khong-thoi gian...")
        reservations = set() # Chứa các ô (r, c, t) đã bị chiếm
        all_paths = []
        max_time = 150 
        
        for i in range(len(starts_xy)):
            sx, sy = starts_xy[i]
            gx, gy = goals_xy[i]
            
            sr = int((sy + self.offset) / self.grid_res)
            sc = int((sx + self.offset) / self.grid_res)
            gr = int((gy + self.offset) / self.grid_res)
            gc = int((gx + self.offset) / self.grid_res)
            
            open_set = []
            heapq.heappush(open_set, (0, (sr, sc, 0)))
            came_from = {}
            g_score = {(sr, sc, 0): 0}
            
            path_found = []
            while open_set:
                _, curr = heapq.heappop(open_set)
                cr, cc, ct = curr
                
                # Đã đến đích
                if cr == gr and cc == gc:
                    while curr in came_from:
                        path_found.append(curr)
                        curr = came_from[curr]
                    path_found.append((sr, sc, 0))
                    path_found.reverse()
                    break
                    
                if ct >= max_time: continue
                    
                # 9 Hành động: 8 hướng tiến + 1 Đứng im (Wait)
                for dr, dc in [(0,1), (1,0), (0,-1), (-1,0), (1,1), (-1,1), (1,-1), (-1,-1), (0,0)]:
                    nr, nc, nt = cr + dr, cc + dc, ct + 1
                    if 0 <= nr < self.rows and 0 <= nc < self.cols:
                        if np.isinf(self.costmap[nr, nc]): continue
                        
                        # Kiểm tra va chạm với tương lai của các xe ưu tiên cao hơn
                        collision = False
                        for dr_m in range(-self.margin, self.margin+1):
                            for dc_m in range(-self.margin, self.margin+1):
                                if (nr+dr_m, nc+dc_m, nt) in reservations:
                                    collision = True
                                    break
                            if collision: break
                        if collision: continue
                        
                        # Phạt hành động di chuyển để ưu tiên việc tiến tới đích, 
                        # nhưng vẫn cho phép đứng im nếu bị block
                        move_cost = 1.0 if (dr == 0 and dc == 0) else np.hypot(dr, dc)
                        tentative_g = g_score[curr] + move_cost
                        
                        if (nr, nc, nt) not in g_score or tentative_g < g_score[(nr, nc, nt)]:
                            came_from[(nr, nc, nt)] = curr
                            g_score[(nr, nc, nt)] = tentative_g
                            f_score = tentative_g + np.hypot(gr-nr, gc-nc) * 1.5
                            heapq.heappush(open_set, (f_score, (nr, nc, nt)))
            
            if not path_found:
                print(f"  -> Robot {i+1} ket cung, lenh dung im 50 buoc.")
                path_found = [(sr, sc, t) for t in range(50)]
            else:
                print(f"  -> Robot {i+1} da ve duong MAPF (dai {len(path_found)} buoc).")

            # Lưu vào bảng Reservation
            for (pr, pc, pt) in path_found:
                for dr_m in range(-self.margin, self.margin+1):
                    for dc_m in range(-self.margin, self.margin+1):
                        reservations.add((pr+dr_m, pc+dc_m, pt))
                        
            # Sau khi đến đích, phải xí chỗ đó đến hết thời gian để xe khác không đâm vào
            last_r, last_c, last_t = path_found[-1]
            for t in range(last_t, max_time + 1):
                for dr_m in range(-self.margin, self.margin+1):
                    for dc_m in range(-self.margin, self.margin+1):
                        reservations.add((last_r+dr_m, last_c+dc_m, t))

            # Quy đổi lại tọa độ thực
            world_path = []
            for (pr, pc, pt) in path_found:
                wx = (pc * self.grid_res) - self.offset
                wy = (pr * self.grid_res) - self.offset
                world_path.append((wx, wy))
            all_paths.append(world_path)
            
        return all_paths

# =====================================================================
# TẦNG 1.5: LOCAL TRACKER 
# =====================================================================
class LocalNMPCTracker:
    def __init__(self, m, global_paths, static_obstacles):
        self.m = m
        self.global_paths = [path.copy() for path in global_paths]
        self.static_obstacles = static_obstacles
        self.vis_subgoals = [None] * m

        # ---> BỔ SUNG DÒNG NÀY ĐỂ GIAO DIỆN CÓ THỂ VẼ ĐƯỜNG A* <---
        self.world_paths = self.global_paths

    def process(self, X_meas, Xref_original):
        Xref_new = Xref_original.copy()
        for i in range(self.m):
            pi = X_meas[3*i:3*i+3]
            path = self.global_paths[i]
            
            min_clearance = float('inf')
            if self.static_obstacles:
                for (ox, oy, orad) in self.static_obstacles:
                    dist = np.hypot(pi[0] - ox, pi[1] - oy) - orad 
                    if dist < min_clearance: min_clearance = dist
            else:
                min_clearance = 10.0 
                
            if min_clearance > 1.0: lookahead_dist = 1.5
            elif min_clearance < 0.3: lookahead_dist = 0.5
            else: lookahead_dist = 0.5 + (min_clearance - 0.3) / (1.0 - 0.3) * (1.5 - 0.5)
            
            while len(path) > 1:
                dist_to_first = np.hypot(path[0][0] - pi[0], path[0][1] - pi[1])
                dist_to_second = np.hypot(path[1][0] - pi[0], path[1][1] - pi[1])
                if dist_to_second < dist_to_first or dist_to_first < 0.2: path.pop(0)
                else: break
                    
            lookahead = None
            for pt in path:
                if np.hypot(pt[0] - pi[0], pt[1] - pi[1]) >= lookahead_dist:
                    lookahead = pt
                    break
            if not lookahead and path: lookahead = path[-1]
                
            if lookahead:
                lx, ly = lookahead
                target_th = np.arctan2(ly - pi[1], lx - pi[0])
                angle_diff = (target_th - pi[2] + np.pi) % (2 * np.pi) - np.pi
                if abs(angle_diff) > np.pi / 2: target_th = (target_th + np.pi) % (2 * np.pi)
                Xref_new[3*i:3*i+3] = [lx, ly, target_th]
                self.vis_subgoals[i] = (lx, ly)
            else:
                self.vis_subgoals[i] = None
        return Xref_new

# =====================================================================
# TRÌNH MÔ PHỎNG CHÍNH 
# =====================================================================
class Simulator:
    def __init__(self, params: NMPCParams, X0: np.ndarray, Xref: np.ndarray,
                 noise: Optional[NoiseConfig] = None, delta_conv: float = 0.08,
                 max_steps: int = 400):
        self.p = params
        self.m = params.m
        self.nmpc = CentralizedNMPC(params)
        self.X_true = np.array(X0, dtype=float).copy()
        self.Xref = np.array(Xref, dtype=float).copy()
        self.U_prev = np.zeros(2 * self.m)
        self.noise = noise or NoiseConfig(enabled=False)
        self._rng = np.random.default_rng(self.noise.seed)
        self.delta_conv = delta_conv
        self.max_steps = max_steps

        self.t = 0.0
        self.k = 0
        self.history_true: List[np.ndarray] = [self.X_true.copy()]
        self.history_meas: List[np.ndarray] = [self._measure()]
        self.history_u: List[np.ndarray] = []
        self.converged = False
        
        self.Xref_original = np.array(Xref, dtype=float).copy()
        
        # --- WATCHDOG & STATE MACHINE ---
        self.state = SystemState.NORMAL_NMPC
        self.stuck_history = [[] for _ in range(self.m)] 
        self.stuck_time_limit = 3.0                      
        self.stuck_threshold = 0.1                       
        self.mapf_escape_paths = [[] for _ in range(self.m)]
        self.mapf_step_index = 0
        
        macro_obstacles = getattr(self.p, 'global_map', self.p.obstacles)
        self.global_planner = GlobalVoronoiPlanner(self.m, params)
        self.global_costmap, self.global_paths = self.global_planner.plan_all_robots(
            self.X_true, self.Xref_original, macro_obstacles
        )
        self.local_tracker = LocalNMPCTracker(self.m, self.global_paths, static_obstacles=macro_obstacles)
        
        # --- KHỞI TẠO MAPF PLANNER ---
        self.mapf_planner = PrioritizedMAPF(self.global_costmap, self.global_planner.grid_res, 
                                            self.global_planner.offset, self.p.r_robot)

    def _measure(self) -> np.ndarray:
        if not self.noise.enabled: return self.X_true.copy()
        z = self.X_true.copy()
        for i in range(self.m):
            z[3 * i] += self._rng.normal(0, self.noise.std_xy)
            z[3 * i + 1] += self._rng.normal(0, self.noise.std_xy)
            z[3 * i + 2] += self._rng.normal(0, self.noise.std_theta)
        return z

    def check_deadlock(self):
        is_deadlock = False
        for i in range(self.m):
            pi = self.X_true[3*i:3*i+2] 
            self.stuck_history[i].append(pi.copy())
            max_history_len = int(self.stuck_time_limit / self.p.Ts)
            if len(self.stuck_history[i]) > max_history_len:
                self.stuck_history[i].pop(0)
                start_pos = self.stuck_history[i][0]
                dist_moved = np.hypot(pi[0] - start_pos[0], pi[1] - start_pos[1])
                if dist_moved < self.stuck_threshold:
                    is_deadlock = True
                    break 
        return is_deadlock

    def step(self):
        if self.converged or self.k >= self.max_steps: return False
        X_meas = self._measure()

        # ==========================================
        # NHÁNH 1: ĐANG CHẠY BÌNH THƯỜNG (NMPC)
        # ==========================================
        if self.state == SystemState.NORMAL_NMPC:
            Xref_lookahead = self.local_tracker.process(X_meas, self.Xref_original)
            info = self.nmpc.solve(X_meas, Xref_lookahead, self.U_prev)
            u0 = info["u0"]  

            X_new = self.X_true.copy()
            for i in range(self.m):
                X_new[3 * i: 3 * i + 3] = unicycle_step_np(self.X_true[3 * i: 3 * i + 3], u0[i], self.p.Ts)
            self.X_true = X_new
            self.U_prev = u0.flatten()
            
            if self.check_deadlock():
                print(f"\n[WATCHDOG] Phat hien BE TAC tai t = {self.t:.2f}s! Kich hoat MAPF...")
                self.state = SystemState.DEADLOCK_RESCUE
                self.stuck_history = [[] for _ in range(self.m)] 
                self.mapf_step_index = 0
                self.mapf_escape_paths = []

        # ==========================================
        # NHÁNH 2: ĐANG CHẾ ĐỘ CỨU HỘ (MAPF Tracking)
        # ==========================================
        elif self.state == SystemState.DEADLOCK_RESCUE:
            # 1. Nếu vừa mới vào nhánh này, kích hoạt MAPF để tính toán
            if self.mapf_step_index == 0 and len(self.mapf_escape_paths) == 0:
                starts_xy = [self.X_true[3*i:3*i+2] for i in range(self.m)]
                goals_xy = [self.Xref_original[3*i:3*i+2] for i in range(self.m)]
                self.mapf_escape_paths = self.mapf_planner.plan(starts_xy, goals_xy)
                self.mapf_step_index = 1 
                
            # 2. Thuật toán bám đuổi (Pure Pursuit) đồng bộ thời gian
            u0 = np.zeros((self.m, 2))
            all_arrived = True   # Ktra xem tat ca xe da den diem thoi gian hien tai chua
            all_finished = True  # Ktra xem da chay het quy dao cuu ho chua
            
            for i in range(self.m):
                pi = self.X_true[3*i:3*i+3]
                path = self.mapf_escape_paths[i]
                target_idx = min(self.mapf_step_index, len(path)-1)
                tx, ty = path[target_idx]
                
                dist = np.hypot(tx - pi[0], ty - pi[1])
                if dist > 0.15: all_arrived = False # Xe nay chua toi diem -> ep xe khac phai doi
                if target_idx < len(path) - 1 or dist > 0.1: all_finished = False
                    
                angle_to_target = np.arctan2(ty - pi[1], tx - pi[0])
                angle_diff = (angle_to_target - pi[2] + np.pi) % (2 * np.pi) - np.pi
                
                if dist < 0.05:
                    v, w = 0.0, 0.0 # Dung im (Hanh dong Wait)
                else:
                    if abs(angle_diff) > 0.6: # Xoay goc truoc roi moi di
                        v = 0.0
                        w = np.sign(angle_diff) * 2.0
                    else:
                        v = max(-0.4, min(0.4, dist * 2.0))
                        w = angle_diff * 3.0
                u0[i] = [v, w]
                
            # Chuyen sang buoc thoi gian tiep theo neu tat ca AGV da den vi tri cua buoc hien tai
            if all_arrived: self.mapf_step_index += 1
                
            # 3. Kiem tra dieu kien Thoat khoi che do Cuu ho
            # Thoát nếu chạy hết quỹ đạo HOẶC đã gỡ kẹt đủ xa (khoảng 25-30 bước ~ 4 mét)
            if all_finished or self.mapf_step_index > 25:
                print(f"[MAPF] Da go ket thanh cong! Tra lai quyen cho NMPC tai t = {self.t:.2f}s...\n")
                self.state = SystemState.NORMAL_NMPC
                self.mapf_escape_paths = [[] for _ in range(self.m)]
                self.mapf_step_index = 0
                
                # Cập nhật lại đường A* toàn cục từ vị trí MỚI SAU KHI GỠ KẸT
                macro_obs = getattr(self.p, 'global_map', self.p.obstacles)
                _, self.global_paths = self.global_planner.plan_all_robots(self.X_true, self.Xref_original, macro_obs)
                self.local_tracker.global_paths = [p.copy() for p in self.global_paths]
                
            # Cập nhật vi trí cho xe
            self.U_prev = u0.flatten()
            X_new = self.X_true.copy()
            for i in range(self.m):
                X_new[3*i:3*i+3] = unicycle_step_np(self.X_true[3*i:3*i+3], u0[i], self.p.Ts)
            self.X_true = X_new

        self.t += self.p.Ts
        self.k += 1
        self.history_true.append(self.X_true.copy())
        self.history_meas.append(X_meas.copy())
        self.history_u.append(self.U_prev.copy())

        err = pose_error_norm(self.X_true, self.Xref_original, self.m)
        if err < self.delta_conv: self.converged = True
        return True

    def run(self, on_step: Optional[Callable[["Simulator"], None]] = None):
        while self.step():
            if on_step is not None: on_step(self)
        return self