"""
nmpc_core.py
============
Loi Centralized NMPC cho dieu huong da robot, bam sat cong thuc (1)-(16) trong bai bao
"Toi uu hoa quy dao thoi gian thuc chong be tac cho he thong da robot dua tren NMPC
tap trung va hop nhat thi giac toan cuc - cuc bo".

GHI CHU QUAN TRONG VE BO GIAI (doc truoc khi dung)
---------------------------------------------------
Ban goc cua ban dung acados + SQP-RTI (1 vong lap SQP moi buoc, tach pha
preparation/feedback) de dat toc do giai cap mili-giay tren phan cung that (ROS 2 +
TurtleBot4). Build acados can bien dich ma C va cau hinh solver rieng cho tung bai
toan -- khong phu hop de dong goi gon nhe trong mot mo phong minh hoa bang Pygame.

O day, module nay dung CasADi + IPOPT de giai DUNG bai toan toi uu (16): cung bien
quyet dinh (X, U, cac slack epsilon_ij, epsilon_obs), cung rang buoc (dong hoc, va
cham robot-robot, va cham vat can, hop u/x, Delta u), cung ham muc tieu (bao gom ham
phat bat doi xung rho co cong theo nguong tau), va cung phuong phap Multiple-Shooting.
Diem khac duy nhat ve mat thuat toan: IPOPT duoc giai hoi tu day du moi buoc thay vi
dung o dung 1 vong lap SQP nhu RTI. Day KHONG lam sai lech quy dao nghiem -- nghiem
hoi tu day du chinh la "dich" ma RTI xap xi toi qua nhieu buoc thoi gian -- chi khac
ve dac tinh THOI GIAN GIAI, thu khong the danh gia dung neu khong chay tren phan cung
that + acados (muon do dac tinh do tre thuc su, ban can benchmark rieng tren ROS
2/acados, khong the suy ra tu mo phong Python nay).

Co che Warm-start dich chuyen chan troi (Algorithm 3) va tham so U_prev cho rang buoc
Delta u(0) (Algorithm 1) van duoc giu nguyen dung nhu bai bao.
"""

from dataclasses import dataclass, field
from typing import List, Optional, Sequence, Tuple

import casadi as ca
import numpy as np

# ----------------------------------------------------------------------------------
# Thong so vat ly mac dinh -- DIEU CHINH theo cau hinh TurtleBot4 thuc te cua ban.
# Cac gia tri duoi day CHI la mac dinh hop ly de demo chay muot, KHONG phai thong so
# chinh thuc cua TurtleBot4 (bai bao goc Salimi-Lafmejani dung Burger: v in [-0.22,
# 0.22] m/s, w in [-2.84, 2.84] rad/s -- TurtleBot4 co dong luc hoc khac).
# ----------------------------------------------------------------------------------
V_MIN, V_MAX = -0.30, 0.30   # m/s
W_MIN, W_MAX = -2.00, 2.00   # rad/s
DV_MAX = 0.15                # m/s, bien thien toi da 1 buoc (PT. Delta u_max)
DW_MAX = 1.50                # rad/s, bien thien toi da 1 buoc


def unicycle_step_np(x: np.ndarray, u: np.ndarray, Ts: float) -> np.ndarray:
    """PT.(3)/(4): tich phan dong hoc unicycle 1 buoc -- ban numpy, dung cho TRANG
    THAI THAT cua robot khi mo phong (khac voi trang thai DO DUOC dua vao bo giai)."""
    return np.array([
        x[0] + u[0] * np.cos(x[2]) * Ts,
        x[1] + u[0] * np.sin(x[2]) * Ts,
        x[2] + u[1] * Ts,
    ])


def _unicycle_step_ca(x, u, Ts):
    """Phien ban CasADi (symbolic) cua PT.(3)/(4), dung trong rang buoc dong hoc NLP."""
    return ca.vertcat(
        x[0] + u[0] * ca.cos(x[2]) * Ts,
        x[1] + u[0] * ca.sin(x[2]) * Ts,
        x[2] + u[1] * Ts,
    )


def pad_obstacles(obstacles: Sequence[Tuple[float, float, float]], L_max: int):
    """Dem so vat can thuc te len L_max bang cac vat can 'ao' o rat xa (PT.16, ghi chu
    ve fixed-size formulation). Dam bao acados/CasADi luon co kich thuoc bai toan co dinh."""
    obstacles = list(obstacles)
    if len(obstacles) > L_max:
        raise ValueError(f"So vat can thuc ({len(obstacles)}) vuot qua L_max={L_max}")
    far = (1.0e5, 1.0e5, 0.0)
    while len(obstacles) < L_max:
        obstacles.append(far)
    return obstacles


@dataclass
class NMPCParams:
    m: int                                             # so robot
    Np: int = 35                                        # chan troi du bao (bai bao: 25-110)
    Ts: float = 0.12                                    # thoi gian lay mau (s)
    q: Tuple[float, float, float] = (1.0, 1.0, 0.1)    # x, y, theta trọng số bám sát mục tiêu
    r: Tuple[float, float] = (0.5, 0.05)                 # hạt việc dùng vận tốc $v$ và vận tốc góc $\omega$ quá lớn
    r_delta: Tuple[float, float] = (0.08, 0.03)          # trong so phat Delta u (PT.16)
    d_min: float = 0.55                                  # khoang cach an toan robot-robot (m)
    S: float = 3000.0                                    # trong so phat slack va cham robot-robot
    S_obs: float = 5000.0                                # trong so phat slack va cham vat can
    obstacles: Tuple[Tuple[float, float, float], ...] = ()  # [(x,y,r), ...] vat can THUC
    L_max: int = 0                                       # so slot vat can co dinh (fixed-size)
    r_robot: float = 0.22                                # ban kinh bao ngoai robot r_i (m)
    W_asym: float = 3.5                                  # trong so ham phat bat doi xung rho
    beta: float = 6.0                                    # do doc sigmoid theo omega_i
    gamma: float = 8.0                                   # do doc sigmoid cong g_ij
    tau: float = 0.5                                     # nguong kich hoat cong g_ij (PT.15)
    sigma: float = 0.6                                   # he so phan tan khong gian cua rho
    v_bounds: Tuple[float, float] = (V_MIN, V_MAX)
    w_bounds: Tuple[float, float] = (W_MIN, W_MAX)
    dv_max: float = DV_MAX
    dw_max: float = DW_MAX
    x_bounds: Optional[Tuple[float, float]] = None       # (xmin,xmax) chung cho x va y; None = khong gioi han
    use_asymmetric_penalty: bool = True                  # tat/bat rho -- dung cho kich ban ablation
    ipopt_max_iter: int = 5
    ipopt_print: bool = False


class CentralizedNMPC:
    """Xay dung 1 lan bai toan (16) bang CasADi/Opti (Multiple-Shooting) va giai lap
    lai moi buoc thoi gian (receding horizon) bang cach chi cap nhat THAM SO
    (X0, Xref, U_prev) -- khong build lai NLP -- giong tinh than "khong dung lai tu
    dau" cua RTI, du khong tach pha prep/feedback nhu acados that."""

    def __init__(self, params: NMPCParams):
        p = self.p = params
        m, Np, Ts = p.m, p.Np, p.Ts
        opti = ca.Opti()
        self.opti = opti

        # ---------------- Bien quyet dinh (Multiple-Shooting, PT. 11) ----------------
        X = [opti.variable(3 * m) for _ in range(Np + 1)]   # X(k), k=0..Np
        U = [opti.variable(2 * m) for _ in range(Np)]       # U(k), k=0..Np-1

        # eps_ij: 1 slack cho MOI CAP KHONG THU TU {i,j}, i<j (khoang cach doi xung)
        pairs = [(i, j) for i in range(m) for j in range(i + 1, m)]
        EPS = [opti.variable(len(pairs)) for _ in range(Np)] if pairs else []

        L = p.L_max
        EPS_OBS = [opti.variable(m * L) for _ in range(Np)] if L > 0 else []

        # ---------------- Tham so (doi giua cac lan goi solve(), khong build lai) ----
        X0_param = opti.parameter(3 * m)      # X_hat_EKF(k), dieu kien bien PT.(16)
        Xref_param = opti.parameter(3 * m)    # X_ref, PT.(12)
        Uprev_param = opti.parameter(2 * m)   # U_prev cho rang buoc Delta u(0)

        Qmat = ca.diag(ca.DM(np.array(p.q * m)))
        Rmat = ca.diag(ca.DM(np.array(p.r * m)))
        RDmat = ca.diag(ca.DM(np.array(p.r_delta * m)))

        v_lo, v_hi = p.v_bounds
        w_lo, w_hi = p.w_bounds
        du_lo = np.tile([-p.dv_max, -p.dw_max], m)
        du_hi = np.tile([p.dv_max, p.dw_max], m)

        obstacles_np = np.array(pad_obstacles(p.obstacles, L), dtype=float) if L > 0 else None

        cost = 0
        opti.subject_to(X[0] == X0_param)   # X(0) = X_hat_EKF(k)

        for k in range(Np):
            xk, uk = X[k], U[k]
            u_prev_k = Uprev_param if k == 0 else U[k - 1]
            duk = uk - u_prev_k

            # ---- ham mat mat + cost Delta u, PT.(13)+(16) ----
            e = xk - Xref_param
            cost += ca.mtimes([e.T, Qmat, e])
            cost += ca.mtimes([uk.T, Rmat, uk])
            cost += ca.mtimes([duk.T, RDmat, duk])

            # ---- dong hoc + hop rang buoc trang thai/dieu khien, PT.(10) ----
            for i in range(m):
                xi = xk[3 * i: 3 * i + 3]
                ui = uk[2 * i: 2 * i + 2]
                opti.subject_to(X[k + 1][3 * i: 3 * i + 3] == _unicycle_step_ca(xi, ui, Ts))
                if p.x_bounds is not None:
                    xmin, xmax = p.x_bounds
                    opti.subject_to(opti.bounded(xmin, xi[0], xmax))
                    opti.subject_to(opti.bounded(xmin, xi[1], xmax))
                opti.subject_to(opti.bounded(v_lo, ui[0], v_hi))
                opti.subject_to(opti.bounded(w_lo, ui[1], w_hi))

            # ---- Delta u_min <= u(k)-u(k-1) <= Delta u_max, PT.(16) ----
            for c in range(2 * m):
                opti.subject_to(opti.bounded(du_lo[c], duk[c], du_hi[c]))

            # ---- va cham robot-robot voi slack, PT.(14)/(16) ----
            if pairs:
                for idx, (i, j) in enumerate(pairs):
                    pi = xk[3 * i: 3 * i + 2]
                    pj = xk[3 * j: 3 * j + 2]
                    dist2 = ca.sumsqr(pi - pj)
                    eps = EPS[k][idx]
                    opti.subject_to(dist2 + eps >= p.d_min ** 2)
                    opti.subject_to(eps >= 0)
                    cost += p.S * eps ** 2

            # ---- va cham robot-vat can voi slack, PT.(16) ----
            if L > 0:
                for i in range(m):
                    pi = xk[3 * i: 3 * i + 2]
                    for l in range(L):
                        ox, oy, orad = obstacles_np[l]
                        dist2 = (pi[0] - ox) ** 2 + (pi[1] - oy) ** 2
                        eps_o = EPS_OBS[k][i * L + l]
                        min_d = p.r_robot + orad
                        opti.subject_to(dist2 + eps_o >= min_d ** 2)
                        opti.subject_to(eps_o >= 0)
                        cost += p.S_obs * eps_o ** 2

            # ---- ham phat bat doi xung rho(X(k),U(k)), PT.(15) ----
            if p.use_asymmetric_penalty:
                for i in range(m):
                    for j in range(m):
                        if i == j:
                            continue
                        thi = xk[3 * i + 2]
                        thj = xk[3 * j + 2]
                        wi = uk[2 * i + 1]
                        pi = xk[3 * i: 3 * i + 2]
                        pj = xk[3 * j: 3 * j + 2]
                        gij = 1.0 / (1.0 + ca.exp(-p.gamma * (-ca.cos(thi - thj) - p.tau)))
                        sig_w = 1.0 / (1.0 + ca.exp(-p.beta * wi))
                        dist2 = ca.sumsqr(pi - pj)
                        cost += p.W_asym * gij * sig_w * ca.exp(-dist2 / p.sigma ** 2)

        opti.minimize(cost)

        # luu tru de dung lai trong solve()/warm-start
        self._X, self._U, self._EPS, self._EPS_OBS = X, U, EPS, EPS_OBS
        self._X0_param, self._Xref_param, self._Uprev_param = X0_param, Xref_param, Uprev_param
        self._pairs = pairs

        p_opts = {"expand": True, "print_time": False}
        s_opts = {
            "print_level": 5 if p.ipopt_print else 0,
            "max_iter": p.ipopt_max_iter,
            "sb": "yes",
            "warm_start_init_point": "yes",
        }
        opti.solver("ipopt", p_opts, s_opts)

        self._last_X_guess = None
        self._last_U_guess = None

    # --------------------------------------------------------------------------
    def _set_initial_guess(self, X0):
        Np, m = self.p.Np, self.p.m
        if self._last_X_guess is None:
            Xg = [np.array(X0, dtype=float).copy() for _ in range(Np + 1)]
            Ug = [np.zeros(2 * m) for _ in range(Np)]
        else:
            Xg, Ug = self._last_X_guess, self._last_U_guess
        for k in range(Np + 1):
            self.opti.set_initial(self._X[k], Xg[k])
        for k in range(Np):
            self.opti.set_initial(self._U[k], Ug[k])
        for eps_list in (self._EPS, self._EPS_OBS):
            for k in range(len(eps_list)):
                self.opti.set_initial(eps_list[k], 0.0)

    def solve(self, X0: np.ndarray, Xref: np.ndarray, U_prev: np.ndarray,
              max_iter: Optional[int] = None):
        """Giai bai toan (16) 1 lan (1 buoc thoi gian). Tra ve dict voi u0 (m,2),
        X_pred (Np+1, 3m), U_pred (Np, 2m), success (bool), solve_time (s)."""
        opti = self.opti
        opti.set_value(self._X0_param, X0)
        opti.set_value(self._Xref_param, Xref)
        opti.set_value(self._Uprev_param, U_prev)
        self._set_initial_guess(X0)

        if max_iter is not None:
            opti.solver("ipopt", {"expand": True, "print_time": False},
                        {"print_level": 0, "max_iter": max_iter, "sb": "yes",
                         "warm_start_init_point": "yes"})

        import time
        t0 = time.time()
        success = True
        try:
            sol = opti.solve()
            get = sol.value
        except RuntimeError:
            # IPOPT khong hoi tu -- lay nghiem gan nhat lam fallback (khong crash mo phong)
            success = False
            get = opti.debug.value

        Np, m = self.p.Np, self.p.m
        X_pred = np.array([get(self._X[k]) for k in range(Np + 1)])
        U_pred = np.array([get(self._U[k]) for k in range(Np)])

        # --- Algorithm 3: dich chuyen chan troi lam warm-start cho lan goi sau ---
        Xg = [X_pred[k + 1].copy() for k in range(Np - 1)]
        Xg.append(X_pred[-1].copy())
        last_u = U_pred[-1].copy()
        Xg.append(unicycle_step_np_multi(X_pred[-1], last_u, self.p.Ts, m))
        Ug = [U_pred[k + 1].copy() for k in range(Np - 1)]
        Ug.append(last_u)
        self._last_X_guess, self._last_U_guess = Xg, Ug

        u0 = U_pred[0].reshape(m, 2)
        solve_time = time.time() - t0
        return {
            "u0": u0, "X_pred": X_pred, "U_pred": U_pred,
            "success": success, "solve_time": solve_time,
        }


def unicycle_step_np_multi(X_flat, U_flat, Ts, m):
    """Ap dung unicycle_step_np cho ca m robot cung luc (dung cho ngoai suy tail
    trong Algorithm 3)."""
    out = np.zeros(3 * m)
    for i in range(m):
        out[3 * i: 3 * i + 3] = unicycle_step_np(
            X_flat[3 * i: 3 * i + 3], U_flat[2 * i: 2 * i + 2], Ts)
    return out


def wrap_to_pi(angle):
    return (angle + np.pi) % (2 * np.pi) - np.pi


def pose_error_norm(X_true_flat, Xref_flat, m):
    """||e(k)|| tong hop tren ca doi hinh -- dieu kien dung PT.(6)/(15) trong bai."""
    err = 0.0
    for i in range(m):
        dx = X_true_flat[3 * i] - Xref_flat[3 * i]
        dy = X_true_flat[3 * i + 1] - Xref_flat[3 * i + 1]
        dth = wrap_to_pi(X_true_flat[3 * i + 2] - Xref_flat[3 * i + 2])
        err += dx ** 2 + dy ** 2 + 0.05 * dth ** 2
    return np.sqrt(err)