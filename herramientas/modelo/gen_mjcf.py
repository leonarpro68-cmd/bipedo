"""Genera el MJCF del bipedo a partir del ensamble Robot_v2 exportado de Inventor.

Entradas : inventor_export/*.stl + ocurrencias.json (exportados del ensamble Robot_v2.iam)
           masas_medidas.json (opcional: gramos medidos en balanza que reemplazan la estimacion)
           servo_sts3215_12v.json (modelo BAM del servo)
Salidas  : OUT/bipedo.xml, OUT/scene_bipedo.xml, OUT/assets/*.stl, OUT/reporte_modelo.json
"""
import json, os, sys, numpy as np, trimesh
HERE = os.path.dirname(os.path.abspath(__file__))
exec(open(f'{HERE}/cero.py').read().split("if __name__")[0])
exec(open(f'{HERE}/masas.py').read())

OUT = os.path.abspath(sys.argv[1]) if len(sys.argv) > 1 else os.path.join(HERE, 'salida')
os.makedirs(OUT + '/assets', exist_ok=True)
MEDIDAS = {}
if os.path.exists(f'{HERE}/masas_medidas.json'):
    MEDIDAS = {k: v for k, v in json.load(open(f'{HERE}/masas_medidas.json')).items()
               if not k.startswith('_') and v is not None}
if MEDIDAS: print('masas medidas usadas:', MEDIDAS)

SIDES = ('left', 'right')
LINKS = [('hip_pitch', 'hip_pitch_link'), ('hip_roll', 'hip_roll_link'), ('hip_yaw', 'hip_yaw_link'),
         ('knee', 'knee_link'), ('ankle_roll', 'ankle_roll_link'), ('ankle_pitch', 'ankle_pitch_link')]
AXIS = {'hip_pitch': (0, 1, 0), 'hip_roll': (1, 0, 0), 'hip_yaw': (0, 0, 1),
        'knee': (0, 1, 0), 'ankle_roll': (1, 0, 0), 'ankle_pitch': (0, 1, 0)}

# ---------------------------------------------------------------- componentes y masa
def componente(o):
    """clave de masa de una ocurrencia (misma clave para izq/der)"""
    n = o['occ']
    if o['parent'] is not None:
        return 'STS3215_rotor' if n in ROTOR else 'STS3215_cuerpo'
    for k, c in (('Torso_v2', 'Torso_v2'), ('Cajon', 'Cajon_bateria'), ('REF_Soporte', 'Soporte_cadera'),
                 ('REF_Joint', 'Joint_cadera'), ('REF_Muslo', 'Muslo'), ('Pantorrilla', 'Pantorrilla_v2'),
                 ('REF_Union', 'Union_tobillo'), ('REF_Pie', 'Pie'), ('Electronica_', None)):
        if n.startswith(k):
            return c or n
    raise KeyError(n)

def piezas_de(o, Tz):
    """lista de (clave, malla en marco mundo cero [mm], tipo) de una ocurrencia"""
    m = mesh(o['doc']).copy(); m.apply_transform(Tz @ W4 @ o['M'])
    c = componente(o)
    if c == 'Pie':
        parts = m.split(only_watertight=False)
        pads = [p for p in parts if abs(abs(p.volume) - 940) < 60]
        body = max(parts, key=lambda p: abs(p.volume))
        for p in pads:
            if p.volume < 0: p.invert()
        if body.volume < 0: body.invert()
        return [('Pie', body, 'pla'), ('Tacones_TPU', trimesh.util.concatenate(pads), 'tpu')]
    if c.startswith('STS3215'):
        return [(c, m, 'servo')]
    if c.startswith('Electronica'):
        return [(c, m, 'elec')]
    return [(c, m, 'pla')]

def link_occs(key):
    return [o for o in occs if asignar(o) == key]

def acumula(items):
    """items: [(masa g, com mm, I_com g mm2)] -> masa, com, I_com"""
    Mt = sum(i[0] for i in items)
    com = sum(i[0] * i[1] for i in items) / Mt
    I = np.zeros((3, 3))
    for m_, c_, I_ in items:
        r = c_ - com; I += I_ + m_ * (np.eye(3) * (r @ r) - np.outer(r, r))
    return Mt, com, I

# ---------------------------------------------------------------- cinematica en cero
P, A, TZ, QPOSE, NSUELA = zero_leg('left')
_, _, TZ_R, QPOSE_R, _ = zero_leg('right')
TZS = {'left': TZ, 'right': TZ_R}

def snap(a, j):
    # El eje del XML debe llevar el SENTIDO real del servo en el ensamble, no solo
    # su direccion: si no, el rango de rangos.json se aplica invertido.
    e = np.array(AXIS[j], float); s = np.sign(a @ e)
    return s * e, float(np.degrees(np.arccos(min(1, abs(a @ e)))))

# origen de cada cuerpo: punto del eje mas cercano al origen del padre
ORIG = {}
prev = np.zeros(3)
res_ang = {}
AXIS_REAL = {}
for j, _ in LINKS:
    e, ang = snap(A[j], j); res_ang[j] = ang
    AXIS_REAL[j] = e
    p = P[j]; t = (prev - p) @ e; o = p + t * e
    if j == 'hip_pitch': o = p.copy()   # origen en el servo de cadera 1
    ORIG[j] = o; prev = o

# ---------------------------------------------------------------- masas por componente
def recolecta(side):
    """dict link -> lista de (clave, malla mundo-cero mm, tipo)"""
    out = {'torso': []}
    for o in occs:
        k = asignar(o)
        if k == 'torso':
            out['torso'] += piezas_de(o, np.eye(4))
        elif k[0] == side:
            out.setdefault(k[1], [])
            out[k[1]] += piezas_de(o, TZS[side][k[1]])
    return out

PIEZAS = recolecta('left')
# masa de servo repartida por volumen
vol_cuerpo = sum(abs(m.volume) for o in occs if o['parent'] == 'C1_der' and o['occ'] in CUERPO for m in [mesh(o['doc'])])
vol_rotor = sum(abs(m.volume) for o in occs if o['parent'] == 'C1_der' and o['occ'] in ROTOR for m in [mesh(o['doc'])])
servo_total = MEDIDAS.get('STS3215', SERVO_CUERPO_G + SERVO_ROTOR_G)
g_cuerpo = servo_total * SERVO_CUERPO_G / (SERVO_CUERPO_G + SERVO_ROTOR_G)
g_rotor = servo_total - g_cuerpo

def masa_estimada(clave, m, tipo):
    if tipo == 'pla': return shell_props(m, RHO_PLA)
    if tipo == 'tpu': return solid_props(m, RHO_TPU * abs(m.volume))
    if tipo == 'elec': return solid_props(m, MEDIDAS.get(clave, ELECTRONICA_G[clave]))
    dens = g_cuerpo / vol_cuerpo if clave == 'STS3215_cuerpo' else g_rotor / vol_rotor
    return solid_props(m, dens * abs(m.volume))

# escala por masas medidas (piezas impresas): factor = medido / estimado de la pieza completa
EST = {}
for link, lst in PIEZAS.items():
    for clave, m, tipo in lst:
        if tipo in ('pla', 'tpu'):
            EST.setdefault(clave, 0.0)
            EST[clave] += masa_estimada(clave, m, tipo)[0] / (1 if link == 'torso' else 1)
ESCALA = {k: (MEDIDAS[k] / v if k in MEDIDAS else 1.0) for k, v in EST.items()}

def inercial(link):
    items = []
    for clave, m, tipo in PIEZAS[link]:
        M, c, I = masa_estimada(clave, m, tipo)
        f = ESCALA.get(clave, 1.0)
        items.append((M * f, c, I * f))
    return acumula(items)

# ---------------------------------------------------------------- mallas visuales
def malla_link(link, origin, mirror=False, max_faces=14000):
    ms = [m for _, m, _ in PIEZAS[link]]
    m = trimesh.util.concatenate(ms).copy()
    m.apply_translation(-origin)
    m.apply_scale(1e-3)
    if len(m.faces) > max_faces:
        try:
            m = m.simplify_quadric_decimation(face_count=max_faces)
        except Exception as ex:
            print('decimacion fallo', link, ex)
    if mirror:
        S = np.diag([1, -1, 1, 1.0]); m.apply_transform(S); m.invert()
    return m

# ---------------------------------------------------------------- colisiones
def aabb_link(link, origin, excluir=()):
    ms = [m for c, m, _ in PIEZAS[link] if c not in excluir]
    v = np.vstack([m.vertices for m in ms]) - origin
    return v.min(0), v.max(0)

def fmt(v, n=6):
    return ' '.join(f'{x:.{n}g}' if abs(x) > 1e-12 else '0' for x in v)

# ---------------------------------------------------------------- servo
SERVO = json.load(open(f'{OUT}/servo_sts3215_12v.json'))

# ---------------------------------------------------------------- construir XML
REPORT = {'residuo_ejes_grados': res_ang, 'pose_inventor_grados': {k: float(np.degrees(v)) for k, v in QPOSE.items()},
          'normal_suela_cero': NSUELA.tolist(), 'masas_g': {}, 'escala_medidas': ESCALA}

def inertial_xml(link, origin, mirror=False):
    M, c, I = inercial(link)
    c = c - origin
    if mirror:
        c = c * np.array([1, -1, 1]); S = np.diag([1, -1, 1.0]); I = S @ I @ S
    Mk = M * 1e-3; ck = c * 1e-3; Ik = I * 1e-9
    return (f'<inertial pos="{fmt(ck)}" mass="{Mk:.5g}" '
            f'fullinertia="{Ik[0,0]:.5e} {Ik[1,1]:.5e} {Ik[2,2]:.5e} {Ik[0,1]:.5e} {Ik[0,2]:.5e} {Ik[1,2]:.5e}"/>'), M

RANGOS = json.load(open(f'{HERE}/rangos.json'))

def body_xml(side, idx, indent):
    j, lname = LINKS[idx]
    mirror = side == 'right'
    sy = -1 if mirror else 1
    origin = ORIG[j]
    parent_origin = np.zeros(3) if idx == 0 else ORIG[LINKS[idx - 1][0]]
    pos = (origin - parent_origin) * 1e-3 * np.array([1, sy, 1])
    ind = ' ' * indent
    iner, M = inertial_xml(j, origin, mirror)
    REPORT['masas_g'][f'{side}_{lname}'] = M
    mname = f'{side}_{lname}'
    malla_link(j, origin, mirror).export(f'{OUT}/assets/{mname}.stl')
    lo, hi = RANGOS[side][j]
    s = [f'{ind}<body name="{side}_{lname}" pos="{fmt(pos)}">',
         f'{ind}  {iner}',
         f'{ind}  <joint name="{side}_{j}_joint" class="sts3215" axis="{fmt(AXIS_REAL[j])}" range="{lo:.4f} {hi:.4f}"/>',
         f'{ind}  <geom class="visual" mesh="{mname}" material="{ "black" if j in ("hip_yaw","ankle_roll") else "pla"}"/>']
    # colisiones (cajas en el marco del cuerpo)
    col = COLISION.get(j)
    if col is not None:
        for gname, (c0, c1) in col.items():
            ctr = (c0 + c1) / 2 * 1e-3 * np.array([1, sy, 1]); half = (c1 - c0) / 2 * 1e-3
            cls = f'foot_{side}' if gname == 'foot' else f'leg_{side}'
            s.append(f'{ind}  <geom name="{side}_{gname}_collision" class="{cls}" type="box" pos="{fmt(ctr)}" size="{fmt(half)}"/>')
    if j == 'ankle_pitch':
        c0, c1 = COLISION[j]['foot']
        ctr = (c0 + c1) / 2 * 1e-3 * np.array([1, sy, 1]); ctr[2] = c0[2] * 1e-3
        s.append(f'{ind}  <site name="{side}_foot" pos="{fmt(ctr)}" size="0.005"/>')
    if idx + 1 < len(LINKS):
        s += body_xml(side, idx + 1, indent + 2)
    s.append(f'{ind}</body>')
    return s

# cajas de colision en marco de cada cuerpo (lado izquierdo; el derecho se espeja)
COLISION = {}
# pie: suela = envolvente de los 4 tacones TPU
pads = [m for c, m, _ in PIEZAS['ankle_pitch'] if c == 'Tacones_TPU'][0]
v = pads.vertices - ORIG['ankle_pitch']
COLISION['ankle_pitch'] = {'foot': (v.min(0), v.max(0))}
# pie (parte alta) contra la otra pierna
lo, hi = aabb_link('ankle_pitch', ORIG['ankle_pitch'], excluir=('Tacones_TPU',))
lo[2] = v.max(0)[2] + 0.5
COLISION['ankle_pitch']['foot_upper'] = (lo + 1, hi - 1)
for j, nm in (('knee', 'shank'), ('hip_yaw', 'thigh'), ('ankle_roll', 'ankle')):
    lo, hi = aabb_link(j, ORIG[j], excluir=('STS3215_rotor',))
    COLISION[j] = {nm: (lo + 1.0, hi - 1.0)}

torso_iner, M_torso = inertial_xml('torso', np.zeros(3))
Z0 = -(ORIG['ankle_pitch'][2] + COLISION['ankle_pitch']['foot'][0][2]) * 1e-3 + 0.002
REPORT['masas_g']['torso'] = M_torso
malla_link('torso', np.zeros(3), max_faces=30000).export(f'{OUT}/assets/torso.stl')
lo, hi = aabb_link('torso', np.zeros(3), excluir=('STS3215_cuerpo',))
IMU = W @ np.array([0.0, 3.5, 40.6])   # centro del alojamiento del IMU (Inventor mm)

sv = SERVO['mujoco']
xml = []
xml.append(f'''<mujoco model="bipedo">
  <!-- Generado por gen_mjcf.py desde Robot_v2.iam (Inventor). NO editar a mano: regenerar.
       Marco: x adelante (lado del tobillo 1), y izquierda, z arriba. Unidades SI.
       Pierna "left" = la que en Inventor lleva sufijo _der (x>0 en Inventor).
       Cero articular: pierna recta, ejes de todos los servos alineados y suela horizontal.
       Servo STS3215 12 V: parametros identificados con BAM (modelo m1) - ver servo_sts3215_12v.json. -->
  <compiler angle="radian" meshdir="assets" autolimits="true"/>
  <option timestep="0.005" integrator="implicitfast"/>

  <default>
    <default class="bipedo">
      <joint damping="{sv['damping']:.4g}" frictionloss="{sv['frictionloss']:.4g}" armature="{sv['armature']:.4g}"/>
      <site group="5" rgba="1 0 0 1"/>
      <default class="sts3215">
        <joint/>
      </default>
      <default class="visual">
        <geom type="mesh" contype="0" conaffinity="0" group="2" density="0"/>
      </default>
      <!-- bits de colision: 1 = piso, 2 = pierna izquierda, 4 = pierna derecha, 8 = torso.
           Cada pierna choca con el piso y con la otra pierna, nunca consigo misma. -->
      <default class="leg_left">
        <geom type="box" group="3" condim="1" contype="2" conaffinity="5" density="0" rgba="0.2 1 0.2 0.3"/>
        <default class="foot_left">
          <!-- suela = envolvente de los 4 tacones de TPU -->
          <geom condim="3" priority="1" friction="0.9 0.01 0.001" rgba="0.2 0.6 1 0.4"/>
        </default>
      </default>
      <default class="leg_right">
        <geom type="box" group="3" condim="1" contype="4" conaffinity="3" density="0" rgba="1 0.6 0.2 0.3"/>
        <default class="foot_right">
          <geom condim="3" priority="1" friction="0.9 0.01 0.001" rgba="0.2 0.6 1 0.4"/>
        </default>
      </default>
      <default class="torso_col">
        <geom type="box" group="3" condim="3" contype="8" conaffinity="1" density="0" rgba="0.8 0.8 0.8 0.3"/>
      </default>
    </default>
  </default>

  <asset>
    <material name="pla" rgba="0.85 0.85 0.88 1"/>
    <material name="black" rgba="0.15 0.15 0.15 1"/>
    <mesh name="torso" file="torso.stl"/>''')
for side in SIDES:
    for j, ln in LINKS:
        xml.append(f'    <mesh name="{side}_{ln}" file="{side}_{ln}.stl"/>')
xml.append('  </asset>\n')
xml.append('  <worldbody>')
xml.append(f'    <body name="torso" pos="0 0 {Z0:.4f}" childclass="bipedo">')
xml.append(f'      <freejoint name="floating_base_joint"/>')
xml.append(f'      {torso_iner}')
xml.append(f'      <geom class="visual" mesh="torso" material="pla"/>')
ctr = (lo + hi) / 2e3; half = (hi - lo) / 2e3
xml.append(f'      <geom name="torso_collision" class="torso_col" pos="{fmt(ctr)}" size="{fmt(half)}"/>')
xml.append(f'      <site name="imu" pos="{fmt(IMU*1e-3)}" size="0.006"/>')
for side in SIDES:
    xml += body_xml(side, 0, 6)
xml.append('    </body>')
xml.append('  </worldbody>\n')
xml.append('''  <sensor>
    <gyro name="imu_ang_vel" site="imu"/>
    <velocimeter name="imu_lin_vel" site="imu"/>
    <accelerometer name="imu_lin_acc" site="imu"/>
    <framequat name="imu_quat" objtype="site" objname="imu"/>
    <subtreeangmom name="root_angmom" body="torso"/>
  </sensor>
</mujoco>''')
open(f'{OUT}/bipedo.xml', 'w').write('\n'.join(xml))
REPORT['servo'] = SERVO
json.dump(REPORT, open(f'{OUT}/reporte_modelo.json', 'w'), indent=1, default=float)
print('ok', REPORT['masas_g'], 'total', sum(REPORT['masas_g'].values()))
# ---------------------------------------------------------------- tabla de componentes
TAB = {}
for link, lst in PIEZAS.items():
    for clave, m, tipo in lst:
        M = masa_estimada(clave, m, tipo)[0] * ESCALA.get(clave, 1.0)
        TAB.setdefault(clave, [0.0, 0, abs(m.volume) / 1000])
        TAB[clave][0] += M; TAB[clave][1] += 1
REPORT['componentes_g'] = {k: {'masa_g_total_en_media_pierna_o_torso': v[0], 'n': v[1]} for k, v in TAB.items()}
json.dump(REPORT, open(f'{OUT}/reporte_modelo.json', 'w'), indent=1, default=float)
for k, v in TAB.items(): print(f'{k:28s} {v[0]:8.1f} g  (n={v[1]}, vol ultima pieza {v[2]:.1f} cm3)')
