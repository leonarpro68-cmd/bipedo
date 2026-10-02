from mjlab.tasks.registry import register_mjlab_task
from src.tasks.velocity.rl import VelocityOnPolicyRunner

from .env_cfgs import bipedo_flat_env_cfg
from .rl_cfg import bipedo_ppo_runner_cfg

register_mjlab_task(
  task_id="Bipedo-Flat",
  env_cfg=bipedo_flat_env_cfg(),
  play_env_cfg=bipedo_flat_env_cfg(play=True),
  rl_cfg=bipedo_ppo_runner_cfg(),
  runner_cls=VelocityOnPolicyRunner,
)
