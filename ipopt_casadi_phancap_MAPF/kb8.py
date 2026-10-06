"""
Kich ban 7 (Sua doi): Doi cho hinh vuong + Vat can ngau nhien (Khong nhieu)
====================================================================
Kich ban "Stress-test" tong hop:
1. 4 robot phai di cheo qua tam (doi mat voi be tac doi dau).
2. Khu vuc giua duoc rai mot so luong lon vat can tinh sinh ngau nhien (cluttered environment).
(Da tat phan nhieu thi giac theo yeu cau).

Chay:  python3 scenario7_random_obs_no_noise.py
       python kb8.py --num_obs 8
"""
import argparse
import numpy as np

from nmpc_core import NMPCParams
from simulator import NoiseConfig
from run_utils import run_scenario

def generate_random_obstacles(num_obs, seed=42):
    """Sinh ngau nhien cac vat can o khu vuc trung tam, tranh cac goc (noi robot xuat phat/dich)"""
    rng = np.random.default_rng(seed)
    obstacles = []
    for _ in range(num_obs):
        # Gioi han vat can trong khoang [-1.2, 1.2] de chua khong gian cac goc (L=1.8)
        ox = rng.uniform(-1.2, 1.2)
        oy = rng.uniform(-1.2, 1.2)
        orad = rng.uniform(0.15, 0.25) # Ban kinh ngau nhien tu 0.15m den 0.25m
        obstacles.append((ox, oy, orad))
    return obstacles

if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--headless", action="store_true")
    ap.add_argument("--num_obs", type=int, default=8, help="So luong vat can ngau nhien")
    ap.add_argument("--seed", type=int, default=12, help="Seed tao ban do ngau nhien")
    args = ap.parse_args()

    # 1. Tat Nhieu thi giac
    noise = NoiseConfig(enabled=False)

    # 2. Sinh vat can ngau nhien
    obstacles = generate_random_obstacles(args.num_obs, args.seed)

    # 3. Cau hinh bo giai NMPC (Ap dung luon cac thong so toi uu de ne muot hon)
    L = 1.8  # Nua canh hinh vuong 
    params = NMPCParams(
        m=4, Np=30, Ts=0.12, d_min=0.5, L_max=len(obstacles),
        obstacles=tuple(obstacles), 
        r_robot=0.18,                     # Tang padding de robot khong ca vao vat can
        q=(4.0, 4.0, 0.6),                # Giam nhe trong so bam dich de robot chiu kho di vong hon
        r=(0.5, 0.05), r_delta=(0.08, 0.03),
        S=4000.0, S_obs=7000.0,          # Giu muc phat 20000
        W_asym=3.5, use_asymmetric_penalty=True,
    )

    # 4. Toa do xuat phat va dich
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

    # Hien thi thong so len man hinh HUD
    def hud(sim):
        return [f"Vat can ngau nhien: {args.num_obs} (seed={args.seed})",
                "Trang thai: KHONG NHIEU"]

    # 5. Chay vong lap mo phong
    run_scenario(
        params, X0, Xref, obstacles=obstacles, noise=noise,
        world_xlim=(-2.6, 2.6), world_ylim=(-2.6, 2.6),
        title=f"Kich ban 7: {args.num_obs} Vat can ngau nhien (Khong Nhieu)",
        out_prefix="scenario7_no_noise", snapshot_every=15,
        headless=args.headless, max_steps=300, delta_conv=0.1,
        screen_size=(850, 850), extra_hud=hud
    )