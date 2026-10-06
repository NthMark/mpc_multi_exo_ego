"""
Kich ban 2: Doi cho doi dau trong hanh lang hep (2 robot)
===========================================================
2 robot dat o hai dau mot duong thang (hanh lang hep, be rong gan bang d_min), yeu
cau hoan doi vi tri cho nhau. Day la kich ban KINH DIEN nhat de kiem tra ham phat bat
doi xung rho trong PT.(15): neu khong co rho, hai robot doi dau chinh dien se rat de
roi vao trang thai "deadlock type 1" (ca hai cung giam toc ve 0 ma khong ben nao chiu
be lai truoc, do tinh doi xung hoan hao cua bai toan). Voi rho, moi robot tu dong be
lai sang phai (quy tac "nhuong duong ben phai"), pha vo tinh doi xung.

Chay:  python3 scenario2_corridor_swap.py
       python3 scenario2_corridor_swap.py --headless
       python3 scenario2_corridor_swap.py --width 0.9   (thu hep hanh lang hon)
"""
import argparse
import numpy as np

from nmpc_core import NMPCParams
from run_utils import run_scenario

if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--headless", action="store_true")
    ap.add_argument("--width", type=float, default=1.6,
                     help="be rong hanh lang (m) -- gan hon d_min = kho hon")
    args = ap.parse_args()

    corridor_half_w = args.width / 2.0
    params = NMPCParams(
        m=2, Np=25, Ts=0.12, d_min=0.5, L_max=0,
        x_bounds=None,
        W_asym=4.0, use_asymmetric_penalty=True,
    )

    X0 = np.array([-1.6, 0.0, 0.0,
                     1.6, 0.0, np.pi])
    Xref = np.array([1.6, 0.0, 0.0,
                     -1.6, 0.0, np.pi])

    run_scenario(
        params, X0, Xref, obstacles=(),
        world_xlim=(-2.0, 2.0), world_ylim=(-corridor_half_w - 0.3, corridor_half_w + 0.3),
        title=f"Kich ban 2: Doi dau hanh lang rong {args.width:.2f} m (2 robot)",
        out_prefix="scenario2", snapshot_every=10,
        headless=args.headless, max_steps=160, delta_conv=0.08,
        screen_size=(900, 420),
    )