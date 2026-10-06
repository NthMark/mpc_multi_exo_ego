"""
Kich ban 4: Nhieu thi giac (Gaussian noise tren toa do do duoc)
=================================================================
Dung lai cau hinh cua Kich ban 1 (doi cho hinh vuong) hoac Kich ban 3 (vat can), NHUNG
chu dong bom nhieu Gaussian vao toa do "do duoc" truoc khi dua vao bo giai NMPC --
trong khi TRANG THAI THAT cua robot van cap nhat chinh xac theo dong hoc (3)/(4). Day
la mo phong lai dung vai tro cua EKF trong kien truc that: bai bao dung EKF de LOC
bot nhieu nay truoc khi dua vao bo giai (Algorithm 2), con o day -- vi phan xu ly
camera khong thuoc pham vi mo phong nay -- nhieu duoc bom THANG vao X(0) de kiem tra
tinh BEN VUNG cua co che RANG BUOC MEM (epsilon_ij, epsilon_obs) khi khong co lop loc
EKF phia truoc: neu chi dung rang buoc cung, nhieu ngau nhien ram lam bai toan vo
nghiem (infeasible) rat thuong xuyen; voi rang buoc mem, bo giai van tra ve nghiem
kha thi moi buoc (Nhan xet 1 trong bai bao).

Cham do nho quanh moi robot = vi tri DO DUOC (co nhieu) dua vao bo giai; than robot
mau = vi tri THAT.

Chay:  python3 scenario4_vision_noise.py                  (nen: doi cho hinh vuong)
       python3 scenario4_vision_noise.py --base obstacles  (nen: vuot vat can)
       python3 scenario4_vision_noise.py --std_xy 0.08     (nhieu manh hon)
       python3 scenario4_vision_noise.py --headless
"""
import argparse
import numpy as np

from nmpc_core import NMPCParams
from simulator import NoiseConfig
from run_utils import run_scenario

if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--headless", action="store_true")
    ap.add_argument("--base", choices=["square", "obstacles"], default="square")
    ap.add_argument("--std_xy", type=float, default=0.05, help="do lech chuan nhieu vi tri (m)")
    ap.add_argument("--std_theta", type=float, default=0.08, help="do lech chuan nhieu goc (rad)")
    ap.add_argument("--seed", type=int, default=7)
    args = ap.parse_args()

    noise = NoiseConfig(enabled=True, std_xy=args.std_xy, std_theta=args.std_theta, seed=args.seed)

    if args.base == "square":
        L = 1.5
        params = NMPCParams(m=4, Np=20, Ts=0.12, d_min=0.55, L_max=0,
                             S=4000.0, W_asym=3.5)
        X0 = np.array([-L, -L, np.deg2rad(45),   L, -L, np.deg2rad(135),
                         L,  L, np.deg2rad(225), -L,  L, np.deg2rad(-45)])
        Xref = np.array([ L,  L, np.deg2rad(45), -L,  L, np.deg2rad(135),
                          -L, -L, np.deg2rad(225), L, -L, np.deg2rad(-45)])
        obstacles = ()
        world_xlim, world_ylim = (-2.0, 2.0), (-2.0, 2.0)
        title_base = "doi cho hinh vuong"
    else:
        obstacles = [(0.0, -0.62, 0.26), (0.0, 0.62, 0.26)]
        params = NMPCParams(m=4, Np=20, Ts=0.12, d_min=0.55, L_max=len(obstacles),
                             obstacles=tuple(obstacles), r_robot=0.16,
                             S=4000.0, S_obs=4000.0, W_asym=3.0)
        lanes = [-1.0, -0.35, 0.35, 1.0]
        X0 = np.concatenate([[-1.9, y, 0.0] for y in lanes])
        Xref = np.concatenate([[1.9, y, 0.0] for y in lanes])
        world_xlim, world_ylim = (-2.15, 2.15), (-1.5, 1.5)
        title_base = "vuot vat can"

    def hud(sim):
        return [f"nhieu: std_xy={args.std_xy:.3f} m, std_theta={args.std_theta:.3f} rad "
                f"(cham do = vi tri do duoc)"]

    run_scenario(
        params, X0, Xref, obstacles=obstacles, noise=noise,
        world_xlim=world_xlim, world_ylim=world_ylim,
        title=f"Kich ban 4: Nhieu thi giac tren nen {title_base}",
        out_prefix=f"scenario4_{args.base}", snapshot_every=15,
        headless=args.headless, max_steps=240, delta_conv=0.12,
        extra_hud=hud,
    )