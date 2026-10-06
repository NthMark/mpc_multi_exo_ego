"""
Kich ban 3: Bang qua khu vuc co vat can tinh (4 robot)
========================================================
4 robot xep hang doc theo canh trai, phai di chuyen ngang sang canh phai (quy dao ly
tuong la 4 duong thang ngang song song). Hai vat can tron co dinh duoc dat chan
ngang lan cua hai robot NGOAI CUNG, buoc chung phai vong tranh trong khi van giu
khoang cach an toan voi 2 robot o lan GIUA (dang di thang qua hanh lang trong o
giua). Day la kich ban ket hop CA HAI loai rang buoc mem trong PT.(16): epsilon_ij
(robot-robot) VA epsilon_obs (robot-vat can) cung luc.

Chay:  python3 scenario3_static_obstacles.py
       python3 scenario3_static_obstacles.py --headless
"""
import argparse
import numpy as np

from nmpc_core import NMPCParams
from run_utils import run_scenario

if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--headless", action="store_true")
    args = ap.parse_args()

    # 2 vat can chan lan TREN va lan DUOI, chua hanh lang trong o giua cho 2 robot giua
    obstacles = [(0.0, -0.62, 0.26), (0.0, 0.62, 0.26)]

    params = NMPCParams(
        m=4, Np=25, Ts=0.12, d_min=0.5, L_max=len(obstacles),
        obstacles=tuple(obstacles), r_robot=0.20,
        S=4000.0, S_obs=5000.0,
        W_asym=3.0, use_asymmetric_penalty=True,
    )

    lanes = [-1.0, -0.35, 0.35, 1.0]
    X0 = np.concatenate([[-1.9, y, 0.0] for y in lanes])
    Xref = np.concatenate([[1.9, y, 0.0] for y in lanes])

    run_scenario(
        params, X0, Xref, obstacles=obstacles,
        world_xlim=(-2.15, 2.15), world_ylim=(-1.5, 1.5),
        title="Kich ban 3: Bang qua vat can tinh (4 robot)",
        out_prefix="scenario3", snapshot_every=12,
        headless=args.headless, max_steps=180, delta_conv=0.1,
    )