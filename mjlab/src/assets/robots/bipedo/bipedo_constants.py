"""Bipedo: constantes del robot para mjlab.

Modelo generado desde el ensamble de Inventor (Robot_v2.iam) con herramientas/gen_mjcf.py.
Servo: Feetech STS3215 12 V, modelo identificado con BAM (Rhoban) sobre 97 ensayos publicos
a 12 V; ver xmls/servo_sts3215_12v.json.
"""

import json
from pathlib import Path

import mujoco

from src import SRC_PATH
from mjlab.actuator import DcMotorActuatorCfg, DelayedActuatorCfg
from mjlab.entity import EntityArticulationInfoCfg, EntityCfg
from mjlab.utils.os import update_assets
from mjlab.utils.spec_config import CollisionCfg

##
# MJCF y mallas.
##

BIPEDO_DIR: Path = SRC_PATH / "assets" / "robots" / "bipedo" / "xmls"
BIPEDO_XML: Path = BIPEDO_DIR / "bipedo.xml"
assert BIPEDO_XML.exists()


def get_assets(meshdir: str) -> dict[str, bytes]:
  assets: dict[str, bytes] = {}
  update_assets(assets, BIPEDO_XML.parent / "assets", meshdir)
  return assets


def get_spec() -> mujoco.MjSpec:
  spec = mujoco.MjSpec.from_file(str(BIPEDO_XML))
  spec.assets = get_assets(spec.meshdir)
  return spec


##
# Servo STS3215 12 V.
##

SERVO = json.loads((BIPEDO_DIR / "servo_sts3215_12v.json").read_text())["mujoco"]

# Firmware del servo: P_Coefficient = 32 (valor de fabrica). Con ese P el servo se
# comporta como un PD con kp ~= SERVO["kp"] N m/rad y un amortiguamiento por fuerza
# contraelectromotriz kd ~= SERVO["kd"] N m s/rad, saturado por la recta par-velocidad
# del motor (2.94 N m a 0 rad/s, 0 N m a 4.72 rad/s).
STS3215_12V = DcMotorActuatorCfg(
  target_names_expr=(r".*_hip_.*_joint", r".*_knee_joint", r".*_ankle_.*_joint"),
  stiffness=SERVO["kp"],
  damping=SERVO["kd"],
  effort_limit=SERVO["effort_limit"],
  saturation_effort=SERVO["saturation_effort"],
  velocity_limit=SERVO["velocity_limit"],
  armature=SERVO["armature"],
  frictionloss=SERVO["frictionloss"],
)

# Latencia del bus (Raspberry Pi -> URT-2 -> servos): 0 a 10 ms (0-2 pasos de 5 ms).
STS3215_12V_CON_RETARDO = DelayedActuatorCfg(
  base_cfg=STS3215_12V,
  delay_target="position",
  delay_min_lag=0,
  delay_max_lag=2,
)

##
# Pose inicial.
##

# Cero articular = pierna recta con la suela horizontal (ver LEEME).
# Signos: cabeceo + = pierna/pie hacia atras (rodilla + = flexion), balanceo + = hacia la
# izquierda del robot, giro + = antihorario visto desde arriba.
HOME_KEYFRAME = EntityCfg.InitialStateCfg(
  pos=(0.0, 0.0, 0.262),
  joint_pos={
    r".*_hip_pitch_joint": 0.30,
    r".*_knee_joint": 0.60,
    r".*_ankle_pitch_joint": -0.30,
  },
  joint_vel={".*": 0.0},
)

##
# Colisiones.
##

# Bits: 1 piso, 2 pierna izquierda, 4 pierna derecha, 8 torso. Cada pierna choca con el
# piso y con la otra pierna; nunca consigo misma. Las suelas (4 tacones de TPU) usan condim 3.
FOOT_REGEX = r"^(left|right)_foot_collision$"
FULL_COLLISION = CollisionCfg(
  geom_names_expr=(r".*_collision",),
  contype={r"^left_.*": 2, r"^right_.*": 4, r"^torso_.*": 8},
  conaffinity={r"^left_.*": 5, r"^right_.*": 3, r"^torso_.*": 1},
  condim={FOOT_REGEX: 3, r"^torso_.*": 3, r".*_collision": 1},
  priority={FOOT_REGEX: 1},
  friction={FOOT_REGEX: (0.9,)},
)

##
# Configuracion final.
##

BIPEDO_ARTICULATION = EntityArticulationInfoCfg(
  actuators=(STS3215_12V_CON_RETARDO,),
  soft_joint_pos_limit_factor=0.9,
)

# Escala de la accion: objetivo = pose_home + 0.3 * accion [rad].
BIPEDO_ACTION_SCALE: float = 0.3


def get_bipedo_robot_cfg() -> EntityCfg:
  """Nueva instancia de la configuracion del bipedo."""
  return EntityCfg(
    init_state=HOME_KEYFRAME,
    collisions=(FULL_COLLISION,),
    spec_fn=get_spec,
    articulation=BIPEDO_ARTICULATION,
  )


if __name__ == "__main__":
  import mujoco.viewer as viewer

  from mjlab.entity.entity import Entity

  robot = Entity(get_bipedo_robot_cfg())
  viewer.launch(robot.spec.compile())
