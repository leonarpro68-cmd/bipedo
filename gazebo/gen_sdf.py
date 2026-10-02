"""Convierte bipedo.xml (MJCF) al modelo SDF de Gazebo.

Uso (env conda unitree_rl_mjlab):  python gen_sdf.py

Lee el MJCF compilado por MuJoCo (asi las inercias y ejes son exactamente los que usa el
entrenamiento) y escribe modelo/bipedo/{model.sdf, model.config, meshes/}.

Armadura: SDF no tiene armadura de articulacion, y la del STS3215 (0.029 kg m^2) es ~100
veces la inercia de los eslabones; sin ella la politica no camina (probado en
referencia_mujoco.py --sin-armadura). Se modela como en el servo real: un rotor por
articulacion, montado en el eslabon padre, girando N veces mas rapido (restriccion mimic)
con inercia armadura/N^2. En el espacio articular aporta N^2 * armadura/N^2 = armadura; a
la inercia del cuerpo entero solo armadura/N^2, despreciable. Requiere bullet-featherstone
(dartsim no implementa mimic en Gazebo Harmonic).

La friccion, el amortiguamiento y el PD del servo NO van en el SDF: los aplica el plugin
BipedoPolicy, igual que el DcMotorActuator de mjlab.
"""

from __future__ import annotations

import json
import shutil
import xml.etree.ElementTree as ET
from pathlib import Path

import mujoco
import numpy as np

XMLS = Path.home() / "unitree_rl_mjlab/src/assets/robots/bipedo/xmls"
AQUI = Path(__file__).resolve().parent
SALIDA = AQUI / "modelo" / "bipedo"
MUNDO = AQUI / "mundo" / "bipedo.sdf"
ONNX = Path.home() / "unitree_rl_mjlab/logs/rsl_rl/bipedo_velocity/2026-09-29_09-59-41/policy.onnx"
DT_FISICA = 0.001  # s; el entrenamiento usa 5 ms en MuJoCo

N_REDUCTORA = 100.0
MASA_ROTOR = 1e-4  # kg; bullet necesita masa > 0. 12 rotores = 1.2 g de 1568 g.
SUELO_Z = 0.262  # altura del torso en la pose home (bipedo_constants.HOME_KEYFRAME)


def f(v) -> str:
  return " ".join(f"{x:.9g}" for x in np.atleast_1d(v))


def pose(pos, quat_wxyz, rel: str | None = None) -> str:
  w, x, y, z = quat_wxyz
  attr = f' relative_to="{rel}"' if rel else ""
  return f'<pose{attr} rotation_format="quat_xyzw">{f(pos)} {f((x, y, z, w))}</pose>'


def inercial(masa, ipos, iquat, diag) -> str:
  return (
    f"<inertial>{pose(ipos, iquat)}<mass>{masa:.9g}</mass><inertia>"
    f"<ixx>{diag[0]:.9g}</ixx><iyy>{diag[1]:.9g}</iyy><izz>{diag[2]:.9g}</izz>"
    "<ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia></inertial>"
  )


def main() -> None:
  m = mujoco.MjModel.from_xml_path(str(XMLS / "bipedo.xml"))
  servo = json.loads((XMLS / "servo_sts3215_12v.json").read_text())["mujoco"]
  armadura = servo["armature"]
  raiz = ET.parse(XMLS / "bipedo.xml").getroot()
  malla_de_cuerpo = {
    b.get("name"): (g.get("mesh"), g.get("material"))
    for b in raiz.iter("body")
    for g in b.findall("geom")
    if g.get("class") == "visual"
  }
  colores = {"pla": "0.85 0.85 0.88 1", "black": "0.15 0.15 0.15 1"}

  (SALIDA / "meshes").mkdir(parents=True, exist_ok=True)
  for stl in (XMLS / "assets").glob("*.stl"):
    shutil.copy2(stl, SALIDA / "meshes" / stl.name)

  links, joints = [], []
  for b in range(1, m.nbody):
    nombre = m.body(b).name
    padre = m.body(m.body_parentid[b]).name if m.body_parentid[b] > 0 else None
    p = []
    if padre is None:
      p.append(pose((0, 0, SUELO_Z), (1, 0, 0, 0)))
    else:
      p.append(pose(m.body_pos[b], m.body_quat[b], rel=padre))
    p.append(inercial(m.body_mass[b], m.body_ipos[b], m.body_iquat[b], m.body_inertia[b]))

    malla, mat = malla_de_cuerpo[nombre]
    p.append(
      f'<visual name="{nombre}_visual"><geometry><mesh><uri>meshes/{malla}.stl</uri></mesh></geometry>'
      f"<material><diffuse>{colores[mat]}</diffuse><ambient>{colores[mat]}</ambient></material></visual>"
    )
    for g in range(m.ngeom):
      if m.geom_bodyid[g] != b or m.geom_type[g] != mujoco.mjtGeom.mjGEOM_BOX:
        continue
      gname = m.geom(g).name
      # condim 1 en MuJoCo = contacto sin friccion (piernas); condim 3 = con friccion.
      mu = float(m.geom_friction[g][0]) if m.geom_condim[g] >= 3 else 0.0
      p.append(
        f'<collision name="{gname}">{pose(m.geom_pos[g], m.geom_quat[g])}'
        f"<geometry><box><size>{f(2 * m.geom_size[g])}</size></box></geometry>"
        f"<surface><friction><ode><mu>{mu}</mu><mu2>{mu}</mu2></ode>"
        f"<bullet><friction>{mu}</friction><friction2>{mu}</friction2></bullet></friction></surface>"
        "</collision>"
      )
    links.append(f'<link name="{nombre}">{"".join(p)}</link>')

    for j in range(m.body_jntadr[b], m.body_jntadr[b] + m.body_jntnum[b]):
      if m.jnt_type[j] != mujoco.mjtJoint.mjJNT_HINGE:
        continue  # la freejoint del torso = modelo libre en Gazebo
      jn = m.joint(j).name
      lo, hi = m.jnt_range[j]
      eje = m.jnt_axis[j]
      joints.append(
        f'<joint name="{jn}" type="revolute"><parent>{padre}</parent><child>{nombre}</child>'
        f"<axis><xyz>{f(eje)}</xyz><limit><lower>{lo:.6f}</lower><upper>{hi:.6f}</upper>"
        "<effort>100</effort><velocity>100</velocity></limit>"
        "<dynamics><damping>0</damping><friction>0</friction></dynamics></axis></joint>"
      )
      # Rotor del servo: en el padre, mismo eje, girando N veces la articulacion.
      rotor = f"{jn.removesuffix('_joint')}_rotor"
      i_eje = armadura / N_REDUCTORA**2
      links.append(
        f'<link name="{rotor}">{pose(m.body_pos[b], m.body_quat[b], rel=padre)}'
        f"{inercial(MASA_ROTOR, (0, 0, 0), (1, 0, 0, 0), (i_eje, i_eje, i_eje))}</link>"
      )
      joints.append(
        f'<joint name="{rotor}_joint" type="revolute"><parent>{padre}</parent><child>{rotor}</child>'
        f"<axis><xyz>{f(eje)}</xyz><limit><lower>-1e16</lower><upper>1e16</upper></limit>"
        f'<mimic joint="{jn}"><multiplier>{N_REDUCTORA}</multiplier><offset>0</offset><reference>0</reference></mimic>'
        "</axis></joint>"
      )

  sdf = (
    '<?xml version="1.0"?>\n<!-- Generado por gen_sdf.py desde bipedo.xml. NO editar a mano. -->\n'
    '<sdf version="1.11"><model name="bipedo">\n'
    + "\n".join(links) + "\n" + "\n".join(joints) + "\n</model></sdf>\n"
  )
  ET.fromstring(sdf.split("\n", 2)[2])  # que sea XML valido
  (SALIDA / "model.sdf").write_text(sdf)
  (SALIDA / "model.config").write_text(
    '<?xml version="1.0"?>\n<model><name>bipedo</name><version>1.0</version>'
    '<sdf version="1.11">model.sdf</sdf><description>Bipedo 12 GDL, servos STS3215 12 V</description></model>\n'
  )
  escribir_mundo(servo)
  masa = sum(m.body_mass[1:])
  print(f"{SALIDA/'model.sdf'}: {m.nbody-1} eslabones, {m.njnt-1} articulaciones + 12 rotores, "
        f"{masa:.5f} kg (+{12*MASA_ROTOR*1000:.1f} g de rotores), N={N_REDUCTORA:g}, I_rotor={armadura/N_REDUCTORA**2:.3g}")


def escribir_mundo(servo: dict) -> None:
  """Mundo con piso, bipedo y el plugin de la politica. Parametros del servo desde el JSON."""
  params = "".join(
    f"<{k}>{servo[k]:.9g}</{k}>"
    for k in ("kp", "kd", "saturation_effort", "velocity_limit", "effort_limit", "frictionloss", "damping")
  )
  gui = (AQUI / "mundo" / "gui.xml").read_text()
  MUNDO.write_text(f"""<?xml version="1.0"?>
<!-- Generado por gen_sdf.py. NO editar a mano. -->
<sdf version="1.11">
  <world name="bipedo">
    <physics name="1ms" type="ignored">
      <max_step_size>{DT_FISICA}</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics">
      <!-- bullet-featherstone: el unico motor de Harmonic con restricciones mimic (rotores) -->
      <engine><filename>gz-physics-bullet-featherstone-plugin</filename></engine>
    </plugin>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <gravity>0 0 -9.81</gravity>
{gui}
    <light type="directional" name="sol">
      <cast_shadows>true</cast_shadows>
      <pose>0 0 10 0 0 0</pose>
      <diffuse>0.8 0.8 0.8 1</diffuse>
      <specular>0.2 0.2 0.2 1</specular>
      <direction>-0.5 0.1 -0.9</direction>
    </light>

    <model name="piso">
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <geometry><plane><normal>0 0 1</normal><size>50 50</size></plane></geometry>
          <surface><friction><ode><mu>1</mu><mu2>1</mu2></ode>
            <bullet><friction>1</friction><friction2>1</friction2></bullet></friction></surface>
        </collision>
        <visual name="visual">
          <geometry><plane><normal>0 0 1</normal><size>50 50</size></plane></geometry>
          <material><ambient>0.25 0.35 0.45 1</ambient><diffuse>0.25 0.35 0.45 1</diffuse></material>
        </visual>
      </link>
    </model>

    <include>
      <uri>model://bipedo</uri>
      <plugin filename="BipedoPolicy" name="bipedo::BipedoPolicy">
        <onnx>{ONNX}</onnx>
        {params}
        <escala_accion>0.3</escala_accion>
        <periodo_marcha>0.5</periodo_marcha>
        <periodo_politica>0.02</periodo_politica>
        <retardo>0.005</retardo>
        <reductora>{N_REDUCTORA:g}</reductora>
        <topic_cmd>/bipedo/cmd_vel</topic_cmd>
        <topic_estado>/bipedo/estado</topic_estado>
      </plugin>
    </include>
  </world>
</sdf>
""")


if __name__ == "__main__":
  main()
