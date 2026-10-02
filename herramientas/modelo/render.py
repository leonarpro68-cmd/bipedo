import os, sys, mujoco, numpy as np
os.environ.setdefault('MUJOCO_GL','egl')
import mediapy
xml=sys.argv[1]; out=sys.argv[2]
m=mujoco.MjModel.from_xml_path(xml); d=mujoco.MjData(m)
pose={'hip_pitch':-0.3,'knee':0.6,'ankle_pitch':-0.3}
for j in range(m.njnt):
    n=m.joint(j).name
    for k,v in pose.items():
        if n.endswith(k+'_joint'): d.qpos[m.jnt_qposadr[j]]=v
d.qpos[2]=0.262
mujoco.mj_forward(m,d)
r=mujoco.Renderer(m,480,640)
imgs=[]
for az,el,show_col in ((135,-15,False),(90,-5,False),(180,-5,False),(135,-15,True)):
    cam=mujoco.MjvCamera(); cam.lookat=[0,0,0.2]; cam.distance=0.9; cam.azimuth=az; cam.elevation=el
    opt=mujoco.MjvOption(); opt.geomgroup[:]=[1,1,1,1 if show_col else 0,0,1]; opt.sitegroup[:]=1
    if show_col: opt.geomgroup[2]=0
    r.update_scene(d,cam,opt); imgs.append(r.render())
top=np.concatenate(imgs[:2],1); bot=np.concatenate(imgs[2:],1)
mediapy.write_image(out,np.concatenate([top,bot],0))
