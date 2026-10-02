import mujoco, numpy as np, json, sys
import os
xml=os.path.abspath(sys.argv[1])
sv=json.load(open(os.path.join(os.path.dirname(xml),'servo_sts3215_12v.json')))['mujoco']
spec=mujoco.MjSpec.from_file(xml)
jn=[j.name for j in spec.joints if j.type==mujoco.mjtJoint.mjJNT_HINGE]
for n in jn:
    a=spec.add_actuator(); a.name=n; a.target=n; a.trntype=mujoco.mjtTrn.mjTRN_JOINT
    a.gainprm[0]=1; a.forcerange=[-10,10]; a.forcelimited=1
m=spec.compile(); d=mujoco.MjData(m)
def pdtorque(qt,q,qd):
    tau=sv['kp']*(qt-q)-sv['kd']*qd
    top=sv['saturation_effort']*(1-qd/sv['velocity_limit']); bot=sv['saturation_effort']*(-1-qd/sv['velocity_limit'])
    return np.clip(tau, np.minimum(bot,sv['effort_limit']*0-1e9)*0+np.maximum(bot,-sv['effort_limit']), np.minimum(top,sv['effort_limit']))
def run(pose, T=3.0, z=None, push=None):
    mujoco.mj_resetData(m,d)
    qa=np.array([pose.get(n.split('_',1)[1].replace('_joint',''),0.0) for n in jn])
    d.qpos[7:]=qa
    mujoco.mj_forward(m,d)
    # apoyar: bajar hasta tocar
    zmin=min(d.site('left_foot').xpos[2], d.site('right_foot').xpos[2]); d.qpos[2]-=zmin-0.0005
    mujoco.mj_forward(m,d)
    maxtau=0; log=[]
    for k in range(int(T/m.opt.timestep)):
        q=d.qpos[7:]; qd=d.qvel[6:]
        d.ctrl[:]=pdtorque(qa,q,qd); maxtau=max(maxtau,np.abs(d.ctrl).max())
        if push and abs(k*m.opt.timestep-1.0)<1e-9: d.qvel[0]+=push
        mujoco.mj_step(m,d)
    up=d.xmat[1].reshape(3,3)[:,2]
    return dict(z=round(d.qpos[2],4), tilt_deg=round(np.degrees(np.arccos(up[2])),2), xy=np.round(d.qpos[:2]*1000,1).tolist(),
                maxtau=round(maxtau,3), qerr_deg=round(np.degrees(np.abs(d.qpos[7:]-qa).max()),2), ncon=d.ncon)
print('cero   ', run({}))
home={'hip_pitch':-0.3,'knee':0.6,'ankle_pitch':-0.3}
print('home   ', run(home))
print('home + empujon 0.3 m/s', run(home, T=3, push=0.3))
