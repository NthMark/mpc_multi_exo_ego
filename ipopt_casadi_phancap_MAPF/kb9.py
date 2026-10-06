"""
Kich ban 9: Giai cuu Be tac bang BFS va Luoi cuc bo (Algorithm 2)
===================================================================
Trien khai dung thuat toan "Frontier-based Deadlock Recovery" tu bai bao:
- Xay dung Local Occupancy Grid.
- Coi cac robot khac nhu vat can dong.
- Tim kiem BFS de dat duoc Sub-goal co Line-of-Sight hoac nam tren bien.
- Co che uu tien ID de tranh dao dong giua cac robot.
"""
import argparse
import numpy as np
import math
from collections import deque

from nmpc_core import NMPCParams, CentralizedNMPC
from simulator import NoiseConfig
from run_utils import run_scenario

# ============================================================================
# 1. CẤU HÌNH LƯỚI CỤC BỘ & THUẬT TOÁN BFS 
# ============================================================================
CELL_SIZE = 0.1  # Do phan giai luoi (m)
L_GRID = 2.0     # Kich thuoc luoi cuc bo (m)
GRID_BINS = int(L_GRID / CELL_SIZE)

def world_to_grid(wx, wy, cx, cy):
    """Chuyen doi toa do thuc (m) sang toa do luoi (col, row) voi tam luoi la (cx, cy)"""
    col = int((wx - cx + L_GRID / 2) / CELL_SIZE)
    row = int((wy - cy + L_GRID / 2) / CELL_SIZE)
    return col, row

def grid_to_world(col, row, cx, cy):
    """Chuyen doi toa do luoi (col, row) sang toa do thuc (m)"""
    wx = cx - L_GRID / 2 + (col + 0.5) * CELL_SIZE
    wy = cy - L_GRID / 2 + (row + 0.5) * CELL_SIZE
    return wx, wy

def bresenham_los(c_start, c_end, grid_matrix):
    """Kiem tra Line-of-Sight (PT. 19) dung thuat toan Bresenham"""
    x0, y0 = c_start
    x1, y1 = c_end
    dx = abs(x1 - x0)
    dy = abs(y1 - y0)
    sx = 1 if x0 < x1 else -1
    sy = 1 if y0 < y1 else -1
    err = dx - dy

    while True:
        # Neu tia nhin cham vat can (gia tri 1)
        if 0 <= x0 < GRID_BINS and 0 <= y0 < GRID_BINS:
            if grid_matrix[y0, x0] == 1:
                return False
        
        if x0 == x1 and y0 == y1:
            break
        e2 = 2 * err
        if e2 > -dy:
            err -= dy
            x0 += sx
        if e2 < dx:
            err += dx
            y0 += sy
            
    return True

def extract_local_grid(p_i, obstacles, robot_positions, r_robot, current_id, eta=0.1):
    """Xay dung ma tran M_i theo (PT. 18)"""
    grid = np.zeros((GRID_BINS, GRID_BINS), dtype=int)
    cx, cy = p_i[0], p_i[1]
    
    for row in range(GRID_BINS):
        for col in range(GRID_BINS):
            wx, wy = grid_to_world(col, row, cx, cy)
            
            # 1. Kiem tra vat can tinh
            is_obs = False
            for (ox, oy, orad) in obstacles:
                if np.hypot(wx - ox, wy - oy) <= (orad + r_robot):
                    is_obs = True
                    break
            
            # 2. Kiem tra cac robot khac (vat can dong)
            if not is_obs:
                for j, p_j in enumerate(robot_positions):
                    if j != current_id:
                        # Khoang cach an toan = r_i + r_j + eta
                        if np.hypot(wx - p_j[0], wy - p_j[1]) <= (2 * r_robot + eta):
                            is_obs = True
                            break
            
            if is_obs:
                grid[row, col] = 1
                
    return grid

def bfs_frontier_search(grid, c_start, final_goal_world, cx, cy):
    """Thuc thi BFS de tim c* theo (PT. 20) va (PT. 21)"""
    queue = deque([c_start])
    visited = set([c_start])
    
    # Chuyen final_goal sang toa do luoi de check LoS
    c_goal = world_to_grid(final_goal_world[0], final_goal_world[1], cx, cy)
    
    frontier_candidates = []
    
    while queue:
        curr = queue.popleft()
        
        # Buoc 3: Uu tien 1 - Kiem tra LoS (PT. 20)
        if bresenham_los(curr, c_goal, grid):
            wx, wy = grid_to_world(curr[0], curr[1], cx, cy)
            return np.array([wx, wy, final_goal_world[2]])
        
        # Buoc 4: Ghi nhan bien luoi (Frontier) lam phuong an du phong
        if curr[0] == 0 or curr[0] == GRID_BINS - 1 or curr[1] == 0 or curr[1] == GRID_BINS - 1:
            frontier_candidates.append(curr)
        
        # Duyet 8 huong lan can
        for dx in [-1, 0, 1]:
            for dy in [-1, 0, 1]:
                if dx == 0 and dy == 0: continue
                nx, ny = curr[0] + dx, curr[1] + dy
                
                if 0 <= nx < GRID_BINS and 0 <= ny < GRID_BINS:
                    if grid[ny, nx] == 0 and (nx, ny) not in visited:
                        visited.add((nx, ny))
                        queue.append((nx, ny))
                        
    # Du phong (PT. 21): Chon diem bien gan nhat neu khong co LoS
    if frontier_candidates:
        best_frontier = min(frontier_candidates, key=lambda f: np.hypot(f[0]-c_start[0], f[1]-c_start[1]))
        wx, wy = grid_to_world(best_frontier[0], best_frontier[1], cx, cy)
        return np.array([wx, wy, final_goal_world[2]])
        
    return None

# ============================================================================
# 2. WATCHDOG & ALGORITHM 2 INTEGRATION
# ============================================================================
m_robots = 4
deadlock_counters = [0] * m_robots
in_recovery_mode = [False] * m_robots
sub_goals = [None] * m_robots
history_meas = [[] for _ in range(m_robots)]

original_solve = CentralizedNMPC.solve

def watchdog_solve(self, X_meas, Xref, U_prev):
    global deadlock_counters, in_recovery_mode, sub_goals, history_meas
    Xref_current = Xref.copy()
    
    global params 
    obstacles = params.obstacles
    r_robot = params.r_robot

    # Lay danh sach vi tri tat ca robot
    robot_positions = [X_meas[3*i : 3*i+2] for i in range(m_robots)]
    
    already_updated = False # Co che Chong dao dong
    
    for i in range(m_robots):
        current_pose = X_meas[3*i : 3*i+3]
        final_goal = Xref[3*i : 3*i+3]
        
        history_meas[i].append(current_pose)
        if len(history_meas[i]) > 5:
            history_meas[i].pop(0)

        # 1. Tinh toan van toc xap xi va khoang cach (PT. 17)
        if len(history_meas[i]) == 5:
            dist_moved = np.hypot(current_pose[0] - history_meas[i][0][0], current_pose[1] - history_meas[i][0][1])
            dist_to_goal = np.hypot(current_pose[0] - final_goal[0], current_pose[1] - final_goal[1])

            if dist_moved < 0.03 and dist_to_goal > 0.4:
                deadlock_counters[i] += 1
            else:
                deadlock_counters[i] = max(0, deadlock_counters[i] - 1)

        # 2. Kich hoat phuc hoi neu ket qua T_wait (vd: 15 khung hinh)
        if deadlock_counters[i] > 15 and not in_recovery_mode[i]:
            if not already_updated: # Chi robot ID nho nhat duoc phep cap nhat trong chu ky nay
                print(f"\n[Algorithm 2] ⚠️ R{i+1} be tac! Khoi tao BFS Local Grid...")
                
                # Buoc 2: Extract Local Grid (PT. 18)
                grid_M = extract_local_grid(current_pose, obstacles, robot_positions, r_robot, i)
                c_start = world_to_grid(current_pose[0], current_pose[1], current_pose[0], current_pose[1])
                
                # Buoc 3 & 4: Tuyen kien LoS hoac Frontier (PT. 20, 21)
                sg = bfs_frontier_search(grid_M, c_start, final_goal, current_pose[0], current_pose[1])
                
                if sg is not None:
                    sub_goals[i] = sg
                    in_recovery_mode[i] = True
                    deadlock_counters[i] = 0
                    already_updated = True # Khoa cac robot khac lai
                    print(f"[Algorithm 2] 🟢 R{i+1} sub-goal: ({sg[0]:.2f}, {sg[1]:.2f})")
            else:
                # Nhuong luot cho robot co ID nho hon, giu nguyen normal mode
                pass

        # 3. Kiem tra trang thai thoat (chuyen tiep giua cac sub-goals neu can)
        if in_recovery_mode[i]:
            Xref_current[3*i : 3*i+3] = sub_goals[i]
            
            # Neu da den gan sub-goal (< 0.25m), xoa mode de he thong tu quyet dinh tiep
            dist_to_subgoal = np.hypot(current_pose[0] - sub_goals[i][0], current_pose[1] - sub_goals[i][1])
            if dist_to_subgoal < 0.25:
                print(f"[Algorithm 2] ✅ R{i+1} da dat Frontier. Tra lai hoac cap nhat tiep!\n")
                in_recovery_mode[i] = False

    return original_solve(self, X_meas, Xref_current, U_prev)

# ============================================================================
# 3. KỊCH BẢN CHÍNH
# ============================================================================
if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--headless", action="store_true")
    args = ap.parse_args()

    # Thuc thi Monkey-patch
    CentralizedNMPC.solve = watchdog_solve

    # Tao moi truong tuong chu U (bep hep) giong Kich ban 8
    obstacles = [
        (-1.0, -0.6, 0.25), (-0.6, -0.4, 0.25), (-0.2, -0.2, 0.25), (-0.3, -0.8, 0.25), 
        (0.6, 0.6, 0.2), (0.8, 0.3, 0.2),
        (1.0, -0.2, 0.25), (1.0, 0.2, 0.25), (1.0, 0.6, 0.25),
        (0.0, 0.0, 0.4)


    ]

    L = 1.8
    params = NMPCParams(
        m=4, Np=25, Ts=0.12, d_min=0.5, L_max=len(obstacles),
        obstacles=tuple(obstacles), r_robot=0.22,                     
        q=(4.0, 4.0, 0.6), r=(0.5, 0.05), r_delta=(0.08, 0.03),
        S=4000.0, S_obs=7000.0,          
        W_asym=3.5, use_asymmetric_penalty=True,
    )

    X0 = np.array([
        -L, -L, np.deg2rad(45),
         L, -L, np.deg2rad(135),
         L,  L, np.deg2rad(225),
        -L,  L, np.deg2rad(-45),
    ])
    Xref = np.array([
         L,  L, np.deg2rad(45),
        -L,  L, np.deg2rad(135),
        -L, -L, np.deg2rad(225),
         L, -L, np.deg2rad(-45),
    ])

    def hud(sim):
        msgs = ["ALGORITHM 2 - TRẠNG THÁI BFS (PT. 20, 21):"]
        for i in range(m_robots):
            if in_recovery_mode[i]:
                msgs.append(f" R{i+1}: 🔴 BFS Sub-goal Active")
            else:
                msgs.append(f" R{i+1}: 🟢 Đang hướng đích chính")
        return msgs

    run_scenario(
        params, X0, Xref, obstacles=obstacles, noise=NoiseConfig(enabled=False),
        world_xlim=(-2.6, 2.6), world_ylim=(-2.6, 2.6),
        title="Kich ban 9: Chống bế tắc bằng BFS Cục bộ",
        out_prefix="scenario9_bfs", snapshot_every=15,
        headless=args.headless, max_steps=350, delta_conv=0.1,
        screen_size=(850, 850), extra_hud=hud
    )