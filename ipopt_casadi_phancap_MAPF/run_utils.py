"""
run_utils.py
============
Ham chay dung chung cho tat ca kich ban: dieu khien vong lap Pygame (SPACE = tam
dung, ESC/dong cua so = thoat, S = chup anh thu cong), tu dong luu anh snapshot theo
buoc de dua truc tiep vao bai bao (kieu Fig.5-10 cua bai bao goc).
"""
import os
import numpy as np

from nmpc_core import NMPCParams, pose_error_norm
from simulator import Simulator, NoiseConfig
from visualization import Renderer, World


def run_scenario(params: NMPCParams, X0, Xref, obstacles=(), noise: NoiseConfig = None,
                  world_xlim=(-2.2, 2.2), world_ylim=(-1.6, 1.6), title="Scenario",
                  out_dir="outputs", out_prefix="scenario", snapshot_every=15,
                  headless=False, max_steps=300, delta_conv=0.1, fps=30,
                  screen_size=(900, 700), extra_hud=None):
    """Chay 1 kich ban day du: mo cua so Pygame, giai NMPC lap lai, ve khung hinh,
    tu dong luu anh moi `snapshot_every` buoc + anh dau + anh cuoi (hoi tu). Tra ve
    Simulator sau khi ket thuc (de script kich ban con lai co the phan tich them)."""

    os.makedirs(out_dir, exist_ok=True)
    sim = Simulator(params, X0, Xref, noise=noise, delta_conv=delta_conv, max_steps=max_steps)
    world = World(world_xlim, world_ylim, screen_size=screen_size)
    r = Renderer(world, params.m, title=title, headless=headless)

    def snap(tag):
        path = os.path.join(out_dir, f"{out_prefix}_{tag}.png")
        r.save_screenshot(path)
        print(f"  [snapshot] {path}")

    paused = False
    step_n = 0
    quit_ = False

    def frame(extra=None):
        lines = [f"loi hoi tu = {pose_error_norm(sim.X_true, sim.Xref, params.m):.3f}"]
        if extra_hud:
            lines += extra_hud(sim)
        if extra:
            lines += extra
        r.draw_frame(sim.X_true, sim.Xref, obstacles=obstacles, t=sim.t, k=sim.k,
                     X_meas_flat=(sim.history_meas[-1] if noise and noise.enabled else None),
                     extra_lines=lines, paused=paused)

    frame()
    snap("t0")

    while not sim.converged and step_n < max_steps:
        quit_, toggled = r.handle_events()
        if quit_:
            break
        if toggled:
            paused = not paused
        if not paused:
            sim.step()
            step_n += 1
            frame()
            if step_n % snapshot_every == 0:
                snap(f"step{step_n:03d}")
        else:
            frame()
        r.tick(fps)

    frame()
    snap("final")
    status = "HOI TU" if sim.converged else ("DUNG (nguoi dung)" if quit_ else "CHUA HOI TU (het max_steps)")
    print(f"[{out_prefix}] {status} sau {sim.k} buoc ({sim.t:.2f} s mo phong).")

    if not headless:
        # giu cua so mo them 1.5s de xem ket qua cuoi truoc khi tu dong dong (bo qua neu quit som)
        if not quit_:
            for _ in range(int(1.5 * fps)):
                q2, _ = r.handle_events()
                if q2:
                    break
                r.tick(fps)
    r.quit()
    return sim