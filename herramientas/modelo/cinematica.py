import json, numpy as np, trimesh
import os
HERE = globals().get('HERE') or os.path.dirname(os.path.abspath(__file__))
exec(open(os.path.join(HERE,'carga.py')).read())
W = np.array([[0,-1,0],[1,0,0],[0,0,1.0]])          # Inventor -> MuJoCo (x adelante, y izquierda, z arriba)
W4 = np.eye(4); W4[:3,:3] = W
# lado Inventor -> lado del robot (frente = -y Inventor => izquierda del robot = +x Inventor)
LADO = {'der':'left', 'izq':'right'}
SERVO = {  # (servo Inventor, articulacion)
 'Servo_cadera_2':'hip_roll','Servo_cadera_3':'hip_yaw','Servo_rodilla':'knee',
 'Servo_tobillo_1':'ankle_roll','Servo_tobillo_2':'ankle_pitch'}
ORDEN = ['hip_pitch','hip_roll','hip_yaw','knee','ankle_roll','ankle_pitch']
EJE_NOM = {'hip_pitch':1,'hip_roll':0,'hip_yaw':2,'knee':1,'ankle_roll':0,'ankle_pitch':1}  # eje principal
LINK = {'hip_pitch':'hip_pitch_link','hip_roll':'hip_roll_link','hip_yaw':'hip_yaw_link',
        'knee':'knee_link','ankle_roll':'ankle_roll_link','ankle_pitch':'ankle_pitch_link'}
ROTOR = ('Composant2:1','Composant3:1','Composant4:1','Tornillo_eje:1')
CUERPO = ('Pieza24:1','connector F:1','vis:1')
def servo_name(inv_prefix, s): return 'C1_'+s if inv_prefix=='C1' else inv_prefix+'_'+s
def joint_of_servo(sv):
    if sv.startswith('C1_'): return 'hip_pitch'
    for k,v in SERVO.items():
        if sv.startswith(k): return v
# asignacion de piezas a eslabones: 'torso' o (lado, joint cuyo hijo es el eslabon)
PIEZA_LINK = {'REF_Soporte_cadera':'hip_pitch','REF_Joint':'hip_roll','REF_Muslo':'hip_yaw',
              'Pantorrilla_v2':'knee','REF_Union_tobillo_vieja':'ankle_roll','REF_Pie':'ankle_pitch'}
NEXT = {ORDEN[i]:ORDEN[i+1] for i in range(5)}
def asignar(o):
    if o['parent'] is None:
        n=o['occ']
        for k,j in PIEZA_LINK.items():
            if n.startswith(k): return (LADO[n.rsplit('_',1)[1]], j)
        return 'torso'
    sv=o['parent']; s=LADO[sv.rsplit('_',1)[1]]; j=joint_of_servo(sv)
    padre = 'torso' if j=='hip_pitch' else (s, ORDEN[ORDEN.index(j)-1])
    hijo = (s, j)
    if j=='hip_yaw':   # cadera 3 montada al reves: cuerpo en el muslo, disco en el Joint
        return padre if o['occ'] in ROTOR else hijo
    return hijo if o['occ'] in ROTOR else padre
def eje_servo(sv):
    o=BYOCC[(sv,'Pieza24:1')]; M=W4@o['M']
    return M[:3,:3]@np.array([12.5,0,0])+M[:3,3], M[:3,2]/np.linalg.norm(M[:3,2])
