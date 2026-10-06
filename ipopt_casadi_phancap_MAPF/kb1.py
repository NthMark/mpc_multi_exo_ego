"""
Kich ban 1: Doi cho vi tri hinh vuong (4 robot)
=================================================
4 robot dat o 4 goc hinh vuong, huong vao tam. Moi robot phai di chuyen den goc DOI
DIEN theo duong cheo -- ca 4 quy dao ly tuong (duong thang) deu CAT NHAU chinh xac
tai tam hinh vuong neu khong co co che tranh va cham/be tac, day la kich ban kinh
dien de kiem tra kha nang giai quyet be tac hinh hoc (deadlock type 3 trong bai bao
goc, Fig.23) cua Centralized NMPC. Tuong duong Scenario 1 trong bai Salimi-Lafmejani
va cong su (Fig.5-6), duoc dung lai o day de doi chieu voi phien ban co ham phat bat
doi xung + rang buoc mem cua ban.

Chay:  python3 scenario1_square_swap.py            (co cua so Pygame truc quan)
       python3 scenario1_square_swap.py --headless (chi xuat anh, khong can man hinh)
"""
import argparse
import numpy as np

from nmpc_core import NMPCParams
from run_utils import run_scenario

if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--headless", action="store_true")
    args = ap.parse_args()

    L = 1.5  # nua canh hinh vuong (m)
    params = NMPCParams(
        m=4, Np=25, Ts=0.12, d_min=0.5, L_max=0,
        q=(1.0, 1.0, 0.1), r=(0.5, 0.05), r_delta=(0.08, 0.03),
        W_asym=3.5, use_asymmetric_penalty=True,
    )

    # goc: duoi-trai(R1), duoi-phai(R2), tren-phai(R3), tren-trai(R4) -- huong vao tam
    X0 = np.array([
        -L, -L, np.deg2rad(45),
         L, -L, np.deg2rad(135),
         L,  L, np.deg2rad(225),
        -L,  L, np.deg2rad(-45),
    ])
    # dich: goc doi dien theo duong cheo, giu nguyen huong ban dau (giong bai bao goc)
    Xref = np.array([
         L,  L, np.deg2rad(45),
        -L,  L, np.deg2rad(135),
        -L, -L, np.deg2rad(225),
         L, -L, np.deg2rad(-45),
    ])

    run_scenario(
        params, X0, Xref, obstacles=(),
        world_xlim=(-2.0, 2.0), world_ylim=(-2.0, 2.0),
        title="Kich ban 1: Doi cho hinh vuong (4 robot)",
        out_prefix="scenario1", snapshot_every=15,
        headless=args.headless, max_steps=220, delta_conv=0.1,
    )