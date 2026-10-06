"""
Kich ban 6: Doi cho hinh vuong qua tam co nhieu vat can tinh (4 robot)
=======================================================================
Ket hop giua Kich ban 1 (4 robot doi goc) va Kich ban 3 (vat can).
4 robot tien vao tam, nhung khu vuc tam bi tran boi nhieu vat can tinh.
Bo giai NMPC phai cung luc xu ly:
  1) Tranh va cham robot - robot thong qua bien nhat eps_ij.
  2) Tranh va cham robot - vat can (5 vat can) thong qua eps_obs.
  3) Giai quyet the doi xung thong qua ham phat bat doi xung rho.

Chay:  python3 scenario6_center_obstacles.py
       python3 scenario6_center_obstacles.py --headless
"""
import argparse
import numpy as np

from nmpc_core import NMPCParams
from run_utils import run_scenario

if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--headless", action="store_true")
    args = ap.parse_args()

    # Mo rong nua canh hinh vuong them mot chut de robot co da danh lai
    L = 1.8  
    
    # Dinh nghia 5 vat can: 1 vat can to o chinh tam, 4 vat can nho nam chan tren cac duong cheo
    obstacles = [
        (0.0, 0.0, 0.3),       # Trung tam
        (-0.7, 0.7, 0.2),      # Goc tren-trai
        (0.7, -0.7, 0.2),      # Goc duoi-phai
        (-0.7, -0.7, 0.2),     # Goc duoi-trai
        (0.7, 0.7, 0.2)        # Goc tren-phai
    ]

    # Cau hinh NMPC: Bat buoc phai truyen L_max = len(obstacles) de CasADi khoi tao dung kich thuoc ma tran
    params = NMPCParams(
        m=4, Np=30, Ts=0.12, d_min=0.5, L_max=len(obstacles),
        obstacles=tuple(obstacles), r_robot=0.20,
        q=(10.0, 10.0, 0.6), r=(0.5, 0.05), r_delta=(0.08, 0.03),
        S=4000.0, S_obs=7000.0,  # Tang nhe S_obs de robot phan ung tot hon voi vat can
        W_asym=3.5, use_asymmetric_penalty=True,
    )

    # Goc xuat phat: duoi-trai(R1), duoi-phai(R2), tren-phai(R3), tren-trai(R4)
    X0 = np.array([
        -L, -L, np.deg2rad(45),
         L, -L, np.deg2rad(135),
         L,  L, np.deg2rad(225),
        -L,  L, np.deg2rad(-45),
    ])
    
    # Dich den: Goc doi dien theo duong cheo
    Xref = np.array([
         L,  L, np.deg2rad(45),
        -L,  L, np.deg2rad(135),
        -L, -L, np.deg2rad(225),
         L, -L, np.deg2rad(-45),
    ])

    # Goi vong lap chay dung chung tu run_utils
    run_scenario(
        params, X0, Xref, obstacles=obstacles,
        world_xlim=(-2.6, 2.6), world_ylim=(-2.6, 2.6),
        title="Kich ban 6: Doi cho hinh vuong co nhieu vat can tai tam",
        out_prefix="scenario6", snapshot_every=15,
        headless=args.headless, max_steps=280, delta_conv=0.1,
        screen_size=(850, 850)
    )