"""
Kich ban 8: Giai cuu Be tac bang Thi giac Toan cuc (White-Space Subgoal)
=======================================================================
- Tao ra mot moi truong voi cum vat can chu U (hoac tuong day) de ep robot bi ket (Deadlock).
- Su dung Watchdog (Giam sat) de phat hien robot dung im.
- Phat tia do (Ray-casting) mo phong Camera Toan cuc de tim khoang trang.
- Tu dong danh lua bo giai NMPC bang cach cap nhat tam thoi Xref.
"""
import argparse
import numpy as np

# Import cac thu vien loi tu he thong cua ban
from nmpc_core import NMPCParams, CentralizedNMPC
from simulator import NoiseConfig
from run_utils import run_scenario

# ============================================================================
# 1. HAM MÔ PHỎNG CAMERA TOÀN CỤC (TÌM KHOẢNG TRẮNG)
# ============================================================================
def find_white_space_subgoal(robot_pos, final_goal, obstacles, r_robot, scan_radius=0.9):
    """Quet 24 tia xung quanh robot de tim toa do an toan gan nhat huong ve dich"""
    rx, ry = robot_pos[0], robot_pos[1]
    best_subgoal = None
    min_cost = float('inf')

    angles = np.linspace(0, 2*np.pi, 24, endpoint=False)
    for ang in angles:
        cx = rx + scan_radius * np.cos(ang)
        cy = ry + scan_radius * np.sin(ang)

        # Kiem tra an toan (co bi trung vao vat can khong?)
        is_safe = True
        for (ox, oy, orad) in obstacles:
            dist = np.hypot(cx - ox, cy - oy)
            if dist < (orad + r_robot + 0.15): # 0.15m la khoang dem an toan
                is_safe = False
                break

        # Neu diem nay la khong gian tu do (khoang trang)
        if is_safe:
            # Tinh diem: Diem nao cang gan dich that thi cang uu tien
            cost = np.hypot(cx - final_goal[0], cy - final_goal[1])
            if cost < min_cost:
                min_cost = cost
                # Giu nguyen toa do (cx, cy) va de goc theta chi thang ve dich
                best_subgoal = np.array([cx, cy, final_goal[2]]) 
                
    return best_subgoal


# ============================================================================
# 2. WATCHDOG (MÁY TRẠNG THÁI GIÁM SÁT BẾ TẮC)
# ============================================================================
m_robots = 4
deadlock_counters = [0] * m_robots
in_recovery_mode = [False] * m_robots
sub_goals = [None] * m_robots
history_meas = [[] for _ in range(m_robots)]

# [QUAN TRONG] Luu lai ham solve() GOC cua bo giai
original_solve = CentralizedNMPC.solve

def watchdog_solve(self, X_meas, Xref, U_prev):
    """
    Ham nay se GHI DE (Override) ham solve() mac din.
    No dong vai tro la nguoi kiem duyet truoc khi dua bai toan cho CasADi.
    """
    global deadlock_counters, in_recovery_mode, sub_goals, history_meas
    
    # Tao ban sao cua Xref de san sang "danh lua" NMPC
    # Tao ban sao cua Xref de san sang "danh lua" NMPC
    Xref_current = Xref.copy()
    
    # Su dung bien params toan cuc duoc khai bao o duoi main
    global params 
    obstacles = params.obstacles
    r_robot = params.r_robot

    for i in range(m_robots):
        current_pose = X_meas[3*i : 3*i+3]
        final_goal = Xref[3*i : 3*i+3]
        
        # Luu lich su 5 buoc gan nhat de tinh van toc
        history_meas[i].append(current_pose)
        if len(history_meas[i]) > 5:
            history_meas[i].pop(0)

        # --- A. PHAT HIEN KET (DEADLOCK DETECTION) ---
        if len(history_meas[i]) == 5:
            dx = current_pose[0] - history_meas[i][0][0]
            dy = current_pose[1] - history_meas[i][0][1]
            dist_moved = np.hypot(dx, dy)
            dist_to_goal = np.hypot(current_pose[0] - final_goal[0], current_pose[1] - final_goal[1])

            # Neu trong 5 buoc (khoang 0.6 giay) robot gan nhu khong nhich (<0.04m) va chua toi dich
            if dist_moved < 0.04 and dist_to_goal > 0.4:
                deadlock_counters[i] += 1
            else:
                deadlock_counters[i] = max(0, deadlock_counters[i] - 1)

        # --- B. KICH HOAT GIAI CUU ---
        # Neu bi ket lien tuc 15 khung hinh (1.8 giay)
        if deadlock_counters[i] > 15 and not in_recovery_mode[i]:
            print(f"\n[Watchdog] ⚠️ Phat hien Robot {i+1} bi ket trong bay! Kich hoat Camera Toan Cuc...")
            sg = find_white_space_subgoal(current_pose, final_goal, obstacles, r_robot)
            
            if sg is not None:
                sub_goals[i] = sg
                in_recovery_mode[i] = True
                deadlock_counters[i] = 0 # Reset bo dem
                print(f"[Watchdog] 🟢 Tim thay khoang trang tai ({sg[0]:.2f}, {sg[1]:.2f}). Chuyen huong Robot {i+1}!")

        # --- C. CAN THIEP VA PHUC HOI ---
        if in_recovery_mode[i]:
            # Danh lua NMPC: Thay dich den bang khoang trang
            Xref_current[3*i : 3*i+3] = sub_goals[i]
            
            # Kiem tra xem da thoat ra chua? (Cach khoang trang < 0.2m)
            dist_to_subgoal = np.hypot(current_pose[0] - sub_goals[i][0], current_pose[1] - sub_goals[i][1])
            if dist_to_subgoal < 0.2:
                print(f"[Watchdog] ✅ Robot {i+1} da thoat thanh cong. Tra lai dich nguyen ban!\n")
                in_recovery_mode[i] = False

    # Sau khi da xuly xong logic Giai cuu, tra lai quyen tinh toan cho NMPC GOC
    return original_solve(self, X_meas, Xref_current, U_prev)

# ============================================================================
# 3. KỊCH BẢN CHÍNH (MAIN EXECUTOR)
# ============================================================================
if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--headless", action="store_true")
    args = ap.parse_args()

    # THỰC THI MONKEY-PATCH: Bat coc ham solve()
    CentralizedNMPC.solve = watchdog_solve

    # Tao mot BUC TUONG CHAN NGANG de bay robot R1 va R2
    obstacles = [
        # --- Bức tường 1 (cũ) ---
        (-1.0, -0.6, 0.25),
        (-0.6, -0.4, 0.25),
        (-0.2, -0.2, 0.25),
        (-0.3, -0.8, 0.25), 
        
        # --- Cụm vật cản lẻ tẻ (cũ) ---
        (0.6, 0.6, 0.2),
        (0.8, 0.3, 0.2),

        # --- THÊM MỚI: Bức tường 2 chặn R3 và R4 ---
        (1.0, -0.2, 0.25),
        (1.0, 0.2, 0.25),
        (1.0, 0.6, 0.25),
        
        # --- THÊM MỚI: Vật cản khổng lồ ở chính giữa sa bàn ---
        (0.0, 0.0, 0.4)
    ]

    L = 1.8
    # Cau hinh NMPC (Da tich hop san thong so xuyen khe muot ma tu truoc)
    params = NMPCParams(
        m=4, Np=20, Ts=0.12, d_min=0.5, L_max=len(obstacles),
        obstacles=tuple(obstacles), 
        r_robot=0.22,                     
        q=(4.0, 4.0, 0.6),                
        r=(0.5, 0.05), r_delta=(0.08, 0.03),
        S=4000.0, S_obs=20000.0,          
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

    # HUD de hien thi len Pygame
    def hud(sim):
        msgs = ["TRẠNG THÁI CAMERA TOÀN CỤC:"]
        for i in range(m_robots):
            if in_recovery_mode[i]:
                msgs.append(f" R{i+1}: DANG GIAI CUU (Tim khoang trang)")
            else:
                msgs.append(f" R{i+1}: Binh thuong")
        return msgs

    noise = NoiseConfig(enabled=False)

    run_scenario(
        params, X0, Xref, obstacles=obstacles, noise=noise,
        world_xlim=(-2.6, 2.6), world_ylim=(-2.6, 2.6),
        title="Kich ban 8: Giai cuu Be tac (White-Space Subgoal)",
        out_prefix="scenario8_recovery", snapshot_every=15,
        headless=args.headless, max_steps=350, delta_conv=0.1,
        screen_size=(850, 850), extra_hud=hud
    )