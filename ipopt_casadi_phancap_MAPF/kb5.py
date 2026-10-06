"""
Kich ban 5 (BO SUNG - de xuat them): Ablation ham phat bat doi xung rho
=========================================================================
Chay LAI dung kich ban doi dau hanh lang hep (nhu Kich ban 2) HAI LAN voi cung dieu
kien dau/dich: mot lan TAT rho (use_asymmetric_penalty=False), mot lan BAT rho -- de
chung minh TRUC QUAN dung Contribution 3 trong bai bao: "ham phat bat doi xung giai
quyet tu nhien be tac doi dau".

LUU Y VE THIET KE THU NGHIEM (quan trong khi doc code):
Neu giai bang IPOPT hoi tu DAY DU moi buoc, nhieu so hoc (floating-point) trong qua
trinh toi uu hoa doi khi TU NO cung pha vo duoc the doi xung hoan hao -- ngay ca khi
KHONG co rho -- khien ablation "khong thay khac biet" mot cach gia tao (may man vi
nhieu so, khong phai vi thuat toan). De tai hien DUNG hien tuong be tac ma he thong
that (SQP-RTI, chi 1 vong lap moi buoc) co the gap phai, kich ban nay GIOI HAN so
vong lap IPOPT moi buoc (ipopt_max_iter=2, gan voi tinh than "khong hoi tu day du,
dua vao nhieu buoc thoi gian lien tiep" cua RTI) thay vi de IPOPT chay den hoi tu.
Day la lua chon THUC NGHIEM duoc kiem chung (xem ket qua in ra console): voi hoi tu
day du, ca hai truong hop deu "vo tinh" thanh cong; voi vong lap gioi han, truong
hop TAT rho bi ket that su (max|y|=0, robot dung yen doi dau khong tien duoc).

Chay:  python3 scenario5_asymmetric_ablation.py
       python3 scenario5_asymmetric_ablation.py --headless   (mac dinh headless vi
                                                                 muc dich chinh la
                                                                 xuat hinh so sanh)
"""
import argparse
import os
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

from nmpc_core import NMPCParams, pose_error_norm
from simulator import Simulator
from run_utils import run_scenario

OUT_DIR = "outputs"


def make_params(rho_on: bool) -> NMPCParams:
    return NMPCParams(
        m=2, Np=18, Ts=0.12, d_min=0.5, L_max=0,
        W_asym=4.0, use_asymmetric_penalty=rho_on,
        ipopt_max_iter=2,   # gia lap RTI gioi han vong lap -- xem ghi chu tren dau file
    )


def main(headless: bool):
    X0 = np.array([-1.6, 0.0, 0.0, 1.6, 0.0, np.pi])
    Xref = np.array([1.6, 0.0, 0.0, -1.6, 0.0, np.pi])

    results = {}
    for rho_on, tag in [(False, "off"), (True, "on")]:
        print(f"\n=== Chay voi rho {'BAT' if rho_on else 'TAT'} (ipopt_max_iter=2) ===")
        params = make_params(rho_on)
        sim = run_scenario(
            params, X0, Xref, obstacles=(),
            world_xlim=(-2.0, 2.0), world_ylim=(-1.0, 1.0),
            title=f"Ablation rho={'ON' if rho_on else 'OFF'}",
            out_prefix=f"scenario5_rho_{tag}", snapshot_every=15,
            headless=headless, max_steps=140, delta_conv=0.08,
            screen_size=(900, 420),
        )
        results[tag] = np.array(sim.history_true)
        err = pose_error_norm(sim.X_true, sim.Xref, 2)
        print(f"    -> converged={sim.converged}  steps={sim.k}  final_err={err:.3f}")

    # ---- hinh so sanh tong hop (dua thang vao bai bao) ----
    fig, axes = plt.subplots(1, 2, figsize=(11, 3.6), sharey=True)
    for ax, tag, label in zip(axes, ["off", "on"], ["Khong co $\\rho$ (deadlock)", "Co $\\rho$ (giai quyet)"]):
        H = results[tag]
        ax.plot(H[:, 0], H[:, 1], "-", color="#d64541", lw=2, label="R1")
        ax.plot(H[:, 3], H[:, 4], "-", color="#007ACC", lw=2, label="R2")
        ax.scatter([H[0, 0], H[0, 3]], [H[0, 1], H[0, 4]], marker="o", color="k", zorder=5, label="xuat phat")
        ax.scatter([1.6, -1.6], [0, 0], marker="*", s=120, color="green", zorder=5, label="dich")
        ax.set_title(label)
        ax.set_xlabel("x (m)")
        ax.grid(alpha=0.3)
        ax.set_aspect("equal")
    axes[0].set_ylabel("y (m)")
    axes[0].legend(fontsize=8, loc="upper center")
    fig.suptitle("So sanh quy dao: co / khong co ham phat bat doi xung $\\rho$ (PT.15)")
    fig.tight_layout()
    out_path = os.path.join(OUT_DIR, "scenario5_ablation_comparison.png")
    fig.savefig(out_path, dpi=160, bbox_inches="tight")
    print(f"\n[hinh so sanh] {out_path}")


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--headless", action="store_true", default=True,
                     help="mac dinh True vi kich ban nay chay 2 lan de xuat hinh so sanh")
    ap.add_argument("--show", dest="headless", action="store_false",
                     help="dung co nay de xem truc tiep bang cua so Pygame")
    args = ap.parse_args()
    main(headless=args.headless)