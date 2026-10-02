"""Mide una politica del bipedo sin visor: velocidad real vs pedida y bamboleo.

Uso:  python medir_politica.py <checkpoint.pt | ultimo> [--envs 64]

Para cada comando fijo, corre N entornos en paralelo, descarta los primeros 2 s
(arranque) y promedia 8 s. El frente del modelo es -x (ESTADO.md, camino 1),
asi que "adelante" = vx negativo.
"""

from __future__ import annotations

import sys
from dataclasses import asdict
from pathlib import Path

REPO = Path(__file__).resolve().parent
sys.path.insert(0, str(REPO))

import torch  # noqa: E402

import mjlab.tasks  # noqa: E402,F401
import src.tasks  # noqa: E402,F401
from mjlab.envs import ManagerBasedRlEnv  # noqa: E402
from mjlab.rl import MjlabOnPolicyRunner, RslRlVecEnvWrapper  # noqa: E402
from mjlab.tasks.registry import load_env_cfg, load_rl_cfg, load_runner_cls  # noqa: E402

from jugar_mando import resolver_checkpoint  # noqa: E402

TAREA = "Bipedo-Flat"
ARRANQUE_S = 2.0
MEDIDA_S = 8.0

# (nombre, vx, vy, wz) en el marco del cuerpo. Frente = -x, izquierda = -y.
COMANDOS = [
  ("adelante 0.35", -0.35, 0.0, 0.0),
  ("adelante 0.20", -0.20, 0.0, 0.0),
  ("atras    0.20", +0.20, 0.0, 0.0),
  ("lateral  0.15", 0.0, -0.15, 0.0),
  ("giro     0.80", 0.0, 0.0, 0.8),
  ("quieto",        0.0, 0.0, 0.0),
]


def main() -> int:
  if len(sys.argv) < 2:
    print(__doc__)
    return 1
  ckpt = resolver_checkpoint(sys.argv[1])
  n_envs = int(sys.argv[sys.argv.index("--envs") + 1]) if "--envs" in sys.argv else 64
  device = "cuda:0" if torch.cuda.is_available() else "cpu"

  env_cfg = load_env_cfg(TAREA, play=True)
  env_cfg.scene.num_envs = n_envs
  agent_cfg = load_rl_cfg(TAREA)
  env = RslRlVecEnvWrapper(ManagerBasedRlEnv(cfg=env_cfg, device=device), clip_actions=agent_cfg.clip_actions)
  runner = (load_runner_cls(TAREA) or MjlabOnPolicyRunner)(env, asdict(agent_cfg), device=device)
  runner.load(str(ckpt), load_cfg={"actor": True}, strict=True, map_location=device)
  policy = runner.get_inference_policy(device=device)

  base = env.unwrapped
  term = base.command_manager.get_term("twist")
  robot = base.scene["robot"]
  cmd = torch.zeros(3, device=device)
  compute_original = term.compute

  def compute_fijo(dt: float) -> None:
    compute_original(dt)
    term.vel_command_b[:, :] = cmd

  term.compute = compute_fijo  # type: ignore[method-assign]
  dt = base.step_dt
  n_arr, n_med = int(ARRANQUE_S / dt), int(MEDIDA_S / dt)

  print(f"\ncheckpoint: {ckpt.parent.name}/{ckpt.name}   entornos: {n_envs}   dt={dt:.3f} s")
  print(f"{'comando':<14} {'pide':>22} | {'real vx':>8} {'real vy':>8} {'real wz':>8} | {'sigue':>6} {'|wz|':>6} {'caidas':>6}")
  with torch.inference_mode():
    for fila in COMANDOS:
      medir(fila, env, policy, robot, cmd, n_arr, n_med, device)
  env.close()
  return 0


def medir(fila, env, policy, robot, cmd, n_arr, n_med, device) -> None:
  nombre, vx, vy, wz = fila
  if True:
    cmd[:] = torch.tensor([vx, vy, wz], device=device)
    obs, _ = env.reset()
    caidas = 0
    suma = torch.zeros(3, device=device)
    suma_abs_wz = torch.zeros((), device=device)
    for k in range(n_arr + n_med):
      obs, _, dones, extras = env.step(policy(obs))
      if k >= n_arr:
        caidas += int(dones.sum())
        v = robot.data.root_link_lin_vel_b
        w = robot.data.root_link_ang_vel_b[:, 2]
        suma += torch.stack([v[:, 0].mean(), v[:, 1].mean(), w.mean()])
        suma_abs_wz += w.abs().mean()
    m = (suma / n_med).tolist()
    abs_wz = float(suma_abs_wz / n_med)
    ref = vx if abs(vx) > 1e-6 else (vy if abs(vy) > 1e-6 else wz)
    real = m[0] if abs(vx) > 1e-6 else (m[1] if abs(vy) > 1e-6 else m[2])
    sigue = f"{100 * real / ref:5.1f}%" if abs(ref) > 1e-6 else "   -  "
    print(f"{nombre:<14} vx={vx:+.2f} vy={vy:+.2f} wz={wz:+.2f} | {m[0]:+8.3f} {m[1]:+8.3f} {m[2]:+8.3f} | {sigue:>6} {abs_wz:6.3f} {caidas:6d}")


if __name__ == "__main__":
  raise SystemExit(main())
