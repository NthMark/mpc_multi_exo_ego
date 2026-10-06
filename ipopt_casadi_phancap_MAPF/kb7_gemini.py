"""
Kich ban 7 (Nang cap Algorithm 2): Doi cho hinh vuong + Vat can ngau nhien + Nhieu thi giac + Chong Be Tac BFS
=============================================================================================================
Tich hop co che Phuc hoi Be tac (Frontier-based Deadlock Recovery) vao moi truong stress-test:
- Nhieu thi giac (Gaussian noise) lam sai lech toa do.
- 8 vat can ngau nhien chan giua ban do.
- Bo giam sat (Watchdog) phat hien be tac va dung BFS tren luoi cuc bo de tim duong thoat (Sub-goal).
"""
import argparse
import numpy as np
from collections import deque

from nmpc_core import NMPCParams, CentralizedNMPC
from simulator import NoiseConfig
from run_utils import run_scenario

# ============================================================================
# 1. HÀM HÌNH HỌC VÀ KHÔNG GIAN LƯỚI CỤC BỘ (ALGORITHM 2)
# ============================================================================
CELL_SIZE = 0.12  
L_GRID = 2.4      
GRID_BINS = int(L_GRID / CELL_SIZE)

def point_seg_dist(p, a, b):
    """Khoang cach tu diem p den doan a-b (dung de check Line-of-Sight lien tuc)"""
    p, a, b = np.asarray(p, float), np.asarray(a, float), np.asarray(b, float)
    ab = b - a
    denom = np.dot(ab, ab)
    if denom < 1e-12: return np.linalg.norm(p - a)
    t = np.clip(np.dot(p - a, ab) / denom, 0.0, 1.0)
    return np.linalg.norm(p - (a + t * ab))

def is_segment_clear(p_from, p_to, obstacles, robot_positions, current_id, r_robot, eta=0.1):
    """Kiem tra tia nhin (LoS) co cat vat can tinh hoac robot khac khong[cite: 15]"""
    for (ox, oy, orad) in obstacles:
        if point_seg_dist((ox, oy), p_from, p_to) < (orad + r_robot):
            return False
    for j, pj in enumerate(robot_positions):
        if j == current_id: continue
        if point_seg_dist(pj, p_from, p_to) < (2 * r_robot + eta):
            return False
    return True

def grid_to_world(col, row, cx, cy):
    wx = cx - L_GRID / 2 + (col + 0.5) * CELL_SIZE
    wy = cy - L_GRID / 2 + (row + 0.5) * CELL_SIZE
    return np.array([wx, wy])

def bfs_frontier_search(cx, cy, final_goal_xy, obstacles, robot_positions, current_id, r_robot):
    """Tim kiem BFS tren luoi cuc bo de chon Sub-goal toi uu[cite: 15]"""
    start_col, start_row = GRID_BINS // 2, GRID_BINS // 2
    Q = deque([(start_col, start_row)])
    visited = {(start_col, start_row)}
    
    c_star = None
    boundary_candidates = []
    
    while Q:
        col, row = Q.popleft()
        cell_w = grid_to_world(col, row, cx, cy)
        
        # Uu tien 1: Kiem tra Line-of-Sight
        if is_segment_clear(cell_w, final_goal_xy, obstacles, robot_positions, current_id, r_robot):
            c_star = (col, row)
            break
            
        # Ghi nhan bien luoi
        if col == 0 or col == GRID_BINS - 1 or row == 0 or row == GRID_BINS - 1:
            boundary_candidates.append((col, row))
            
        # Duyet 8 huong
        for dc in [-1, 0, 1]:
            for dr in [-1, 0, 1]:
                if dc == 0 and dr == 0: continue
                nc, nr = col + dc, row + dr
                if 0 <= nc < GRID_BINS and 0 <= nr < GRID_BINS and (nc, nr) not in visited:
                    nw = grid_to_world(nc, nr, cx, cy)
                    # Kiem tra o nay co bi chiem dung khong (PT. 18)[cite: 15]
                    occupied = False
                    for (ox, oy, orad) in obstacles:
                        if np.hypot(nw[0]-ox, nw[1]-oy) <= (orad + r_robot):
                            occupied = True; break
                    if not occupied:
                        for j, pj in enumerate(robot_positions):
                            if j != current_id and np.hypot(nw[0]-pj[0], nw[1]-pj[1]) <= (2*r_robot + 0.1):
                                occupied = True; break
                    if not occupied:
                        visited.add((nc, nr))
                        Q.append((nc, nr))

    # [BẢN VÁ LỖI]: Logic chon Sub-goal chong Rút lui vô hạn & Đâm tường
    if c_star is not None:
        chosen = c_star
    else:
        if boundary_candidates:
            current_pos = np.array([cx, cy])
            # Loc cac bien NHIN THAY DUOC tu vi tri hien tai
            visible_bounds = [c for c in boundary_candidates 
                              if is_segment_clear(current_pos, grid_to_world(c[0], c[1], cx, cy), obstacles, robot_positions, current_id, r_robot)]
            if visible_bounds:
                # Chon bien nhin thay co khoang cach gan dich that nhat
                chosen = min(visible_bounds, key=lambda c: np.hypot(grid_to_world(c[0], c[1], cx, cy)[0] - final_goal_xy[0], 
                                                                    grid_to_world(c[0], c[1], cx, cy)[1] - final_goal_xy[1]))
            else:
                # Thoat hiem ra bien gan robot nhat de co gang go the bi
                chosen = min(boundary_candidates, key=lambda c: np.hypot(grid_to_world(c[0], c[1], cx, cy)[0] - cx, 
                                                                         grid_to_world(c[0], c[1], cx, cy)[1] - cy))
        else:
            chosen = (start_col, start_row)

    sub_xy = grid_to_world(chosen[0], chosen[1], cx, cy)
    heading = np.arctan2(sub_xy[1] - cy, sub_xy[0] - cx)
    return np.array([sub_xy[0], sub_xy[1], heading])

# ============================================================================
# 2. WATCHDOG (GIÁM SÁT BẾ TẮC)
# ============================================================================
m_robots = 4
deadlock_counters = [0] * m_robots
in_recovery_mode = [False] * m_robots
sub_goals = [None] * m_robots
history_meas = [deque(maxlen=8) for _ in range(m_robots)]

original_solve = CentralizedNMPC.solve

def watchdog_solve(self, X_meas, Xref, U_prev):
    global deadlock_counters, in_recovery_mode, sub_goals, history_meas
    Xref_current = Xref.copy()
    
    global params 
    obstacles = params.obstacles
    r_robot = params.r_robot
    robot_positions = [X_meas[3*i : 3*i+2] for i in range(m_robots)]
    
    already_updated = False # Chong dao dong
    
    for i in range(m_robots):
        current_pose = X_meas[3*i : 3*i+3]
        final_goal = Xref[3*i : 3*i+3]
        history_meas[i].append(current_pose)

        if len(history_meas[i]) == 8:
            dist_moved = np.hypot(current_pose[0] - history_meas[i][0][0], current_pose[1] - history_meas[i][0][1])
            dist_to_goal = np.hypot(current_pose[0] - final_goal[0], current_pose[1] - final_goal[1])

            # Phat hien ket: cua so 8 buoc (~1s), di chuyen < 0.05m[cite: 15]
            if dist_moved < 0.05 and dist_to_goal > 0.35:
                deadlock_counters[i] += 1
            else:
                deadlock_counters[i] = max(0, deadlock_counters[i] - 1)

        # Kich hoat phuc hoi neu ket > 15 khung hinh
        if deadlock_counters[i] > 15 and not in_recovery_mode[i]:
            if not already_updated:
                print(f"\n[Watchdog] ⚠️ R{i+1} be tac! Kich hoat BFS...")
                sg = bfs_frontier_search(current_pose[0], current_pose[1], final_goal[:2], obstacles, robot_positions, i, r_robot)
                sub_goals[i] = sg
                in_recovery_mode[i] = True
                deadlock_counters[i] = 0
                already_updated = True
                print(f"[Watchdog] 🟢 R{i+1} sub-goal: ({sg[0]:.2f}, {sg[1]:.2f})")

        # Kiem tra thoat khoi sub-goal
        if in_recovery_mode[i]:
            Xref_current[3*i : 3*i+3] = sub_goals[i]
            # Kiem tra neu da nhin thay truc tiep dich that hoac tien sat sub-goal
            if is_segment_clear(current_pose[:2], final_goal[:2], obstacles, robot_positions, i, r_robot):
                print(f"[Watchdog] ✅ R{i+1} da thay dich that. Tra lai quy dao!\n")
                in_recovery_mode[i] = False
            elif np.hypot(current_pose[0] - sub_goals[i][0], current_pose[1] - sub_goals[i][1]) < 0.2:
                # Den sub-goal ma chua thay dich -> tiep tuc BFS de tim duong tiep
                sg = bfs_frontier_search(current_pose[0], current_pose[1], final_goal[:2], obstacles, robot_positions, i, r_robot)
                sub_goals[i] = sg

    return original_solve(self, X_meas, Xref_current, U_prev)

# ============================================================================
# 3. KỊCH BẢN CHÍNH
# ============================================================================
def generate_random_obstacles(num_obs, seed=42):
    """Sinh ngau nhien cac vat can o khu vuc trung tam[cite: 14]"""
    rng = np.random.default_rng(seed)
    obstacles = []
    for _ in range(num_obs):
        ox = rng.uniform(-1.2, 1.2)
        oy = rng.uniform(-1.2, 1.2)
        orad = rng.uniform(0.15, 0.25)
        obstacles.append((ox, oy, orad))
    return obstacles

if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--headless", action="store_true")
    ap.add_argument("--num_obs", type=int, default=8)
    ap.add_argument("--std_xy", type=float, default=0.04)
    ap.add_argument("--std_theta", type=float, default=0.06)
    ap.add_argument("--seed", type=int, default=12)
    args = ap.parse_args()

    # Thuc thi Monkey-patch
    CentralizedNMPC.solve = watchdog_solve

    noise = NoiseConfig(enabled=True, std_xy=args.std_xy, std_theta=args.std_theta, seed=args.seed)
    obstacles = generate_random_obstacles(args.num_obs, args.seed)

    L = 1.8 
    params = NMPCParams(
        m=4, Np=45, Ts=0.12, d_min=0.5, L_max=len(obstacles),
        obstacles=tuple(obstacles), 
        r_robot=0.20,                     
        q=(4.0, 4.0, 0.6),                
        r=(0.5, 0.05), r_delta=(0.08, 0.03),
        S=4000.0, S_obs=8000.0,          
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
        msgs = [f"Nhieu thi giac (std_xy={args.std_xy}m), Vat can: {args.num_obs} (seed={args.seed})"]
        for i in range(m_robots):
            if in_recovery_mode[i]:
                msgs.append(f" R{i+1}: 🔴 BFS Sub-goal Active")
        return msgs

    run_scenario(
        params, X0, Xref, obstacles=obstacles, noise=noise,
        world_xlim=(-2.6, 2.6), world_ylim=(-2.6, 2.6),
        title=f"Kich ban 7 (Nang cap): Nhieu thi giac + {args.num_obs} Vat can ngau nhien + BFS",
        out_prefix="scenario7_recovery", snapshot_every=15,
        headless=args.headless, max_steps=400, delta_conv=0.1,
        screen_size=(850, 850), extra_hud=hud
    )