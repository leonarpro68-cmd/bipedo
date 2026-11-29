"""Mide el rango articular que usa una politica y lo compara con los topes del robot real.

Uso:  python medir_rangos.py <checkpoint.pt | ultimo> <mapa_articulaciones.json> [--envs 64]

Corre los comandos de medir_politica.py (2 s de arranque + 8 s de medida) y para cada
articulacion da min, p1, p99, max y el % de tiempo fuera de los topes reales.
"""
from __future__ import annotations
import json, math, sys
from pathlib import Path
REPO = Path(__file__).resolve().parent
sys.path.insert(0, str(REPO))
import torch  # noqa: E402
from dataclasses import asdict  # noqa: E402
import mjlab.tasks  # noqa: E402,F401
import src.tasks  # noqa: E402,F401
from mjlab.envs import ManagerBasedRlEnv  # noqa: E402
from mjlab.rl import MjlabOnPolicyRunner, RslRlVecEnvWrapper  # noqa: E402
from mjlab.tasks.registry import load_env_cfg, load_rl_cfg, load_runner_cls  # noqa: E402
from jugar_mando import resolver_checkpoint  # noqa: E402
from medir_politica import TAREA, ARRANQUE_S, MEDIDA_S, COMANDOS  # noqa: E402


def main() -> int:
  ckpt = resolver_checkpoint(sys.argv[1])
  mapa = json.load(open(sys.argv[2]))["servos"]
  n_envs = int(sys.argv[sys.argv.index("--envs") + 1]) if "--envs" in sys.argv else 64
  device = "cuda:0" if torch.cuda.is_available() else "cpu"
  k = 2 * math.pi / 4096
  topes = {}
  for s in mapa.values():
    a, b = [s["signo"] * (p - 2048) * k for p in s["tope_pasos"]]
    topes[s["articulacion"]] = (min(a, b), max(a, b))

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
  nombres = robot.joint_names
  cmd = torch.zeros(3, device=device)
  orig = term.compute
  def fijo(dt):
    orig(dt); term.vel_command_b[:, :] = cmd
  term.compute = fijo
  dt = base.step_dt
  n_arr, n_med = int(ARRANQUE_S / dt), int(MEDIDA_S / dt)
  todo = []
  print(f"checkpoint: {ckpt.parent.name}/{ckpt.name}  entornos {n_envs}")
  with torch.inference_mode():
    for nombre, vx, vy, wz in COMANDOS:
      cmd[:] = torch.tensor([vx, vy, wz], device=device)
      obs, _ = env.reset()
      qs = []
      for i in range(n_arr + n_med):
        obs, *_ = env.step(policy(obs))
        if i >= n_arr:
          qs.append(robot.data.joint_pos.clone())
      q = torch.cat(qs).cpu()
      todo.append(q)
      fuera = [f"{nombres[j].replace('_joint','')}={100*((q[:,j]<topes[nombres[j]][0])|(q[:,j]>topes[nombres[j]][1])).float().mean():.1f}%"
               for j in range(len(nombres)) if nombres[j] in topes]
      fuera = [f for f in fuera if not f.endswith("=0.0%")]
      print(f"  {nombre:<14} fuera de topes: {', '.join(fuera) or 'nada'}")
  q = torch.cat(todo)
  print(f"\n{'articulacion':<24} {'min':>7} {'p1':>7} {'p99':>7} {'max':>7} | {'tope real':>17} | fuera")
  for j, n in enumerate(nombres):
    c = q[:, j]; lo, hi = topes.get(n, (-9, 9))
    p1, p99 = torch.quantile(c[::7], torch.tensor([0.01, 0.99])).tolist()
    f = 100 * ((c < lo) | (c > hi)).float().mean()
    print(f"{n:<24} {c.min():+7.3f} {p1:+7.3f} {p99:+7.3f} {c.max():+7.3f} | [{lo:+.3f},{hi:+.3f}] | {f:5.1f}%")
  env.close()
  return 0

if __name__ == "__main__":
  raise SystemExit(main())
