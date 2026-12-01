"""Tarea de seguimiento de velocidad en piso plano para el bipedo.

Parte de la configuracion base de unitree_rl_mjlab y la escala a un robot de 1.6 kg y
0.46 m de alto con servos de 2.9 N m.
"""

import math

from src.assets.robots import BIPEDO_ACTION_SCALE, get_bipedo_robot_cfg
from mjlab.envs import ManagerBasedRlEnvCfg
from mjlab.envs.mdp import dr
from mjlab.envs.mdp.actions import JointPositionActionCfg
from mjlab.managers.event_manager import EventTermCfg
from mjlab.managers.reward_manager import RewardTermCfg
from mjlab.managers.scene_entity_config import SceneEntityCfg
from mjlab.sensor import ContactMatch, ContactSensorCfg
from mjlab.tasks.velocity import mdp
from mjlab.tasks.velocity.mdp import UniformVelocityCommandCfg
from src.tasks.velocity.velocity_env_cfg import make_velocity_env_cfg

FOOT_SITES = ("left_foot", "right_foot")
FOOT_GEOMS = ("left_foot_collision", "right_foot_collision")
FOOT_BODIES = r"^(left_ankle_pitch_link|right_ankle_pitch_link)$"
GAIT_PERIOD = 0.5  # s (un humanoide de 0.8 m usa 0.6; el periodo escala con sqrt(largo de pierna))


def bipedo_flat_env_cfg(play: bool = False) -> ManagerBasedRlEnvCfg:
  cfg = make_velocity_env_cfg()

  # ---------------------------------------------------------------- simulacion
  # 5 ms de fisica, politica a 50 Hz (decimation 4).
  cfg.sim.njmax = 300
  cfg.sim.nconmax = None
  cfg.sim.mujoco.ccd_iterations = 50
  cfg.sim.contact_sensor_maxmatch = 64

  cfg.scene.entities = {"robot": get_bipedo_robot_cfg()}

  # Piso plano, sin escaner de terreno.
  assert cfg.scene.terrain is not None
  cfg.scene.terrain.terrain_type = "plane"
  cfg.scene.terrain.terrain_generator = None
  cfg.scene.sensors = tuple(
    s for s in (cfg.scene.sensors or ()) if s.name != "terrain_scan"
  )
  del cfg.observations["actor"].terms["height_scan"]
  del cfg.observations["critic"].terms["height_scan"]
  cfg.curriculum.pop("terrain_levels", None)

  # ---------------------------------------------------------------- sensores de contacto
  feet_ground_cfg = ContactSensorCfg(
    name="feet_ground_contact",
    primary=ContactMatch(mode="subtree", pattern=FOOT_BODIES, entity="robot"),
    secondary=ContactMatch(mode="body", pattern="terrain"),
    fields=("found", "force"),
    reduce="netforce",
    num_slots=1,
    track_air_time=True,
  )
  self_collision_cfg = ContactSensorCfg(
    name="self_collision",
    primary=ContactMatch(mode="subtree", pattern="torso", entity="robot"),
    secondary=ContactMatch(mode="subtree", pattern="torso", entity="robot"),
    fields=("found", "force"),
    reduce="none",
    num_slots=1,
    history_length=4,
  )
  cfg.scene.sensors = (cfg.scene.sensors or ()) + (feet_ground_cfg, self_collision_cfg)

  # ---------------------------------------------------------------- acciones y observaciones
  joint_pos_action = cfg.actions["joint_pos"]
  assert isinstance(joint_pos_action, JointPositionActionCfg)
  joint_pos_action.scale = BIPEDO_ACTION_SCALE

  cfg.observations["actor"].terms["phase"].params["period"] = GAIT_PERIOD
  cfg.observations["critic"].terms["phase"].params["period"] = GAIT_PERIOD
  cfg.observations["critic"].terms["foot_height"].params["asset_cfg"].site_names = FOOT_SITES

  # ---------------------------------------------------------------- comandos (escala del robot)
  twist_cmd = cfg.commands["twist"]
  assert isinstance(twist_cmd, UniformVelocityCommandCfg)
  twist_cmd.viz.z_offset = 0.55
  twist_cmd.ranges.lin_vel_x = (-0.35, 0.2)
  twist_cmd.ranges.lin_vel_y = (-0.15, 0.15)
  twist_cmd.ranges.ang_vel_z = (-0.8, 0.8)
  cfg.curriculum["command_vel"].params["velocity_stages"] = [
    {"step": 0, "lin_vel_x": (-0.2, 0.1), "lin_vel_y": (-0.1, 0.1), "ang_vel_z": (-0.5, 0.5)},
    {"step": 2000 * 24, "lin_vel_x": (-0.35, 0.2), "lin_vel_y": (-0.15, 0.15), "ang_vel_z": (-0.8, 0.8)},
  ]

  # ---------------------------------------------------------------- eventos y aleatorizacion
  cfg.events["push_robot"].params["velocity_range"] = {
    "x": (-0.25, 0.25), "y": (-0.25, 0.25), "z": (-0.1, 0.1),
    "roll": (-0.3, 0.3), "pitch": (-0.3, 0.3), "yaw": (-0.4, 0.4),
  }
  cfg.events["reset_base"].params["pose_range"]["x"] = (-0.3, 0.3)
  cfg.events["reset_base"].params["pose_range"]["y"] = (-0.3, 0.3)
  cfg.events["foot_friction"].params["asset_cfg"].geom_names = FOOT_GEOMS
  cfg.events["foot_friction"].params["ranges"] = (0.4, 1.3)  # TPU sobre piso de laboratorio
  cfg.events["base_com"].params["asset_cfg"].body_names = ("torso",)
  cfg.events["base_com"].params["ranges"] = {0: (-0.015, 0.015), 1: (-0.01, 0.01), 2: (-0.015, 0.015)}
  cfg.events["encoder_bias"].params["bias_range"] = (-0.02, 0.02)  # calibracion del cero (~1 grado)

  # Masas: la bateria y las piezas impresas no pesan exactamente lo estimado.
  cfg.events["torso_mass"] = EventTermCfg(
    mode="startup",
    func=dr.body_mass,
    params={"asset_cfg": SceneEntityCfg("robot", body_names=("torso",)), "operation": "scale", "ranges": (0.9, 1.1)},
  )
  cfg.events["leg_mass"] = EventTermCfg(
    mode="startup",
    func=dr.body_mass,
    params={"asset_cfg": SceneEntityCfg("robot", body_names=(r".*_link",)), "operation": "scale", "ranges": (0.9, 1.1)},
  )
  # Servo: ganancias, friccion y armadura alrededor de lo identificado.
  cfg.events["servo_gains"] = EventTermCfg(
    mode="startup",
    func=dr.pd_gains,
    params={"asset_cfg": SceneEntityCfg("robot"), "kp_range": (0.8, 1.2), "kd_range": (0.8, 1.2), "operation": "scale"},
  )
  cfg.events["servo_friction"] = EventTermCfg(
    mode="startup",
    func=dr.joint_friction,
    params={"asset_cfg": SceneEntityCfg("robot", joint_names=(r".*_joint",)), "operation": "scale", "ranges": (0.6, 1.4)},
  )
  cfg.events["servo_armature"] = EventTermCfg(
    mode="startup",
    func=dr.joint_armature,
    params={"asset_cfg": SceneEntityCfg("robot", joint_names=(r".*_joint",)), "operation": "scale", "ranges": (0.8, 1.2)},
  )

  # ---------------------------------------------------------------- recompensas
  # Seguimiento: el std por defecto (0.5 m/s, 0.71 rad/s) es enorme para un robot de
  # 0.35 m/s; con 0.11 m/s de error ya cobraba el 95 %. Se estrecha (aprobado por Leo).
  cfg.rewards["track_linear_velocity"].params["std"] = 0.15
  cfg.rewards["track_angular_velocity"].params["std"] = 0.25
  cfg.rewards["pose"].params["std_standing"] = {".*": 0.05}
  cfg.rewards["pose"].params["std_walking"] = {
    r".*hip_pitch.*": 0.4, r".*hip_roll.*": 0.12, r".*hip_yaw.*": 0.12,
    r".*knee.*": 0.4, r".*ankle_pitch.*": 0.2, r".*ankle_roll.*": 0.08,
  }
  cfg.rewards["pose"].params["std_running"] = {
    r".*hip_pitch.*": 0.5, r".*hip_roll.*": 0.2, r".*hip_yaw.*": 0.2,
    r".*knee.*": 0.5, r".*ankle_pitch.*": 0.25, r".*ankle_roll.*": 0.1,
  }
  cfg.rewards["pose"].params["running_threshold"] = 0.3

  cfg.rewards["body_orientation_l2"].params["asset_cfg"].body_names = ("torso",)
  cfg.rewards["body_ang_vel"].params["asset_cfg"].body_names = ("torso",)
  cfg.rewards["foot_clearance"].params["asset_cfg"].site_names = FOOT_SITES
  cfg.rewards["foot_clearance"].params["target_height"] = 0.035
  # 2026-11-30 (aprobado por Leo): el robot real arrastraba los pies (levante 6-19 mm en sim).
  # Antes: foot_clearance -1.0 y foot_slip -0.25 (defaults). Backup: env_cfgs.py.bak_pre_levante_pie
  cfg.rewards["foot_clearance"].weight = -3.0
  cfg.rewards["foot_slip"].weight = -1.0
  cfg.rewards["foot_slip"].params["asset_cfg"].site_names = FOOT_SITES
  # 2026-11-30 (aprobado por Leo): -3 en foot_clearance no subio el pie (esa recompensa se
  # esquiva moviendo el pie mas lento). Esta mide la altura MAXIMA de cada paso al aterrizar.
  from src.tasks.velocity.mdp import feet_swing_height
  cfg.rewards["foot_swing_height"] = RewardTermCfg(
    func=feet_swing_height,
    weight=-5.0,  # -1.0 se estanco en ~13 mm (corrida 19-48-10)
    params={
      "sensor_name": "feet_ground_contact",
      "target_height": 0.035,
      "command_name": "twist",
      "command_threshold": 0.1,
      "asset_cfg": SceneEntityCfg("robot", site_names=FOOT_SITES),
    },
  )
  cfg.rewards["foot_gait"].params["period"] = GAIT_PERIOD
  cfg.rewards["self_collisions"] = RewardTermCfg(
    func=mdp.self_collision_cost,
    weight=-1.0,
    params={"sensor_name": self_collision_cfg.name, "force_threshold": 2.0},
  )
  # Servos de 2.9 N m: castigar el par cerca de la saturacion.
  cfg.rewards["torques"] = RewardTermCfg(func=mdp.joint_torques_l2, weight=-2.0e-3)

  # ---------------------------------------------------------------- visor
  cfg.viewer.body_name = "torso"
  cfg.viewer.distance = 1.2
  cfg.viewer.elevation = -10.0

  if play:
    cfg.episode_length_s = int(1e9)
    cfg.observations["actor"].enable_corruption = False
    cfg.events.pop("push_robot", None)
    cfg.curriculum = {}
    twist_cmd.ranges.lin_vel_x = (-0.35, 0.2)
    twist_cmd.ranges.lin_vel_y = (-0.15, 0.15)
    twist_cmd.ranges.ang_vel_z = (-0.8, 0.8)

  return cfg
