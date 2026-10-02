import os
HERE = globals().get('HERE') or os.path.dirname(os.path.abspath(__file__))
exec(open(os.path.join(HERE,'cinematica.py')).read())
def rot(axis, ang):
    a=axis/np.linalg.norm(axis); K=np.array([[0,-a[2],a[1]],[a[2],0,-a[0]],[-a[1],a[0],0]])
    return np.eye(3)+np.sin(ang)*K+(1-np.cos(ang))*K@K
def T_about(p,a,ang):
    T=np.eye(4); R=rot(a,ang); T[:3,:3]=R; T[:3,3]=p-R@p; return T
def solve1(f, lo=-np.pi/2, hi=np.pi/2):
    xs=np.linspace(lo,hi,3601); v=np.array([abs(f(x)) for x in xs]); x=xs[v.argmin()]
    for h in (1e-3,1e-5,1e-7):
        xs=np.linspace(x-h*1000,x+h*1000,2001); v=np.array([abs(f(x)) for x in xs]); x=xs[v.argmin()]
    return x
_PAD={}
def pads_normal(Tfoot, side):
    if side not in _PAD:
        o=[o for o in top if o['occ'].startswith('REF_Pie') and LADO[o['occ'].rsplit('_',1)[1]]==side][0]
        m=mesh(o['doc']).copy(); m.apply_transform(W4@o['M'])
        parts=[p for p in m.split(only_watertight=False) if abs(abs(p.volume)-940)<60]
        best=None
        for p in parts:
            fn=p.face_normals; Ar=p.area_faces
            # la cara plana mas grande de cada tacon (la de apoyo, la mas baja)
            for sgn in (1,-1):
                pass
        # normal de apoyo: la de las caras cuya normal esta mas cerca de -z en la pose, ponderada por area
        n=np.zeros(3)
        for p in parts:
            fn=p.face_normals; Ar=p.area_faces; k=fn[:,2]<-0.8; n+=(fn[k]*Ar[k,None]).sum(0)
        _PAD[side]=(-n/np.linalg.norm(n), parts, len(parts))
    n0,parts,_=_PAD[side]
    return Tfoot[:3,:3]@n0, parts
def _unused(Tfoot, side):
    # normal medio de las caras inferiores de los tacones TPU (cuerpos de ~0.94 cm3 del pie)
    o=[o for o in top if o['occ'].startswith('REF_Pie') and LADO[o['occ'].rsplit('_',1)[1]]==side][0]
    m=mesh(o['doc']).copy(); m.apply_transform(Tfoot@W4@o['M'])
    parts=[s for s in m.split(only_watertight=False) if abs(abs(s.volume)-940)<60]
    n=np.zeros(3)
    for s in parts:
        fn=s.face_normals; A=s.area_faces; k=fn[:,2]<-0.9; n+= (fn[k]*A[k,None]).sum(0)
    return -n/np.linalg.norm(n), parts
def zero_leg(side):
    s_inv={'left':'der','right':'izq'}[side]
    names={'hip_pitch':'C1_'+s_inv,'hip_roll':'Servo_cadera_2_'+s_inv,'hip_yaw':'Servo_cadera_3_'+s_inv,
           'knee':'Servo_rodilla_'+s_inv,'ankle_roll':'Servo_tobillo_1_'+s_inv,'ankle_pitch':'Servo_tobillo_2_'+s_inv}
    P={};A={}
    for j in ORDEN: P[j],A[j]=eje_servo(names[j])
    T={j:np.eye(4) for j in ORDEN}   # transformacion acumulada del eslabon hijo de j
    q_pose={}
    def apply(k, Tk):
        for j in ORDEN[ORDEN.index(k):]:
            T[j]=Tk@T[j]
        for j in ORDEN[ORDEN.index(k)+1:]:
            P[j]=Tk[:3,:3]@P[j]+Tk[:3,3]; A[j]=Tk[:3,:3]@A[j]
    crit={'hip_pitch':('hip_roll',2),'hip_roll':('hip_yaw',1),'hip_yaw':('knee',0),
          'knee':('ankle_roll',2),'ankle_roll':('ankle_pitch',2)}
    for j in ORDEN[:-1]:
        nxt,comp=crit[j]
        f=lambda th: (rot(A[j],th)@A[nxt])[comp]
        th=solve1(f); q_pose[j]=-th; apply(j, T_about(P[j],A[j],th))
    j='ankle_pitch'
    def f(th):
        n,_=pads_normal(T_about(P[j],A[j],th)@T[j], side); return n[0]
    th=solve1(f, -0.5, 0.5); q_pose[j]=-th; apply(j, T_about(P[j],A[j],th))
    n,_=pads_normal(T[j], side)
    return P,A,T,q_pose,n
if __name__=='__main__':
    for side in ('left','right'):
        P,A,T,q,n=zero_leg(side)
        print(side,'pose Inventor (grados):',{k:round(np.degrees(v),2) for k,v in q.items()})
        for j in ORDEN: print('  ',j,P[j].round(2),A[j].round(5))
        print('   normal suela',n.round(5))
