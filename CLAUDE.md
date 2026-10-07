# CLAUDE.md

Centralized NMPC multi-robot navigation simulator (Pygame + CasADi/IPOPT) accompanying a
Vietnamese-language paper on deadlock-free real-time trajectory optimization with
global/local vision fusion. All code lives in `ipopt_casadi_phancap_MAPF/`; scripts
import each other as top-level modules, so run them from inside that directory.

## Setup & run

```bash
pip install -r requirements.txt
cd ipopt_casadi_phancap_MAPF
python3 kb1.py --headless     # no display needed; PNG snapshots go to outputs/
```

There is no test suite or linter. A headless scenario run is the smoke test
(`kb1.py` takes ~10 s). Runs overwrite the committed PNGs in `outputs/` — run from a
scratch copy if you don't want to change them.

## Architecture

- `nmpc_core.py` — `NMPCParams` + `CentralizedNMPC`: builds problem (16) once with
  `casadi.Opti` (multiple shooting, unicycle dynamics, soft robot–robot / robot–obstacle
  constraints via slacks, Δu bounds, gated asymmetric penalty ρ) and re-solves each step
  by updating parameters `X0`, `Xref`, `U_prev`. Horizon-shift warm start (Algorithm 3).
  `ipopt_max_iter` (default 5) deliberately truncates IPOPT to mimic SQP-RTI.
- `simulator.py` — hierarchical loop: `GlobalVoronoiPlanner` (grid A* on a clearance
  costmap) → `LocalNMPCTracker` (adaptive lookahead sub-goal fed as `Xref`) → NMPC.
  A watchdog (`check_deadlock`) switches to `DEADLOCK_RESCUE`, which plans with
  `PrioritizedMAPF` (space-time A* with reservations) and pure-pursuit tracks it, then
  replans globally and hands control back to NMPC. Optional `params.global_map`
  overrides the obstacle set used by the global planner.
- `visualization.py` — Pygame renderer (`World` m↔px, `Renderer`); headless via
  `SDL_VIDEODRIVER=dummy`.
- `run_utils.py` — `run_scenario(...)`: shared loop, keyboard controls, snapshots.
- Scenario scripts: `kb1`–`kb6`, `kb8`, `kb9`, `kb7_gemini.py`,
  `scenario7_random_obs_noise.py`, `scenario8_deadlock_recovery.py`.
  `kb7_gemini.py`, `kb9.py`, `scenario8_*.py` monkey-patch `CentralizedNMPC.solve`
  with a `watchdog_solve` to inject their own deadlock recovery.

## Conventions

- Comments/docstrings are Vietnamese, mostly without diacritics; equation and
  algorithm numbers (PT.(16), Algorithm 1–3) refer to the paper — keep them.
- State vectors are flat: `X` is `3m` (`x, y, θ` per robot), `U` is `2m` (`v, ω`).
- `ipopt_casadi_phancap_MAPF/Readme.md` lists `scenarioN_*.py` names; the actual files
  are mostly `kbN.py`.
