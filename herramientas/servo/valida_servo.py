"""Valida la version MuJoCo del modelo del servo contra los ensayos reales (12 V)."""
import json, glob, sys, numpy as np, mujoco
from bam.testbench_mujoco import Pendulum
sv = json.load(open(sys.argv[1]))
mj = sv['mujoco']; bam = sv['bam_m1']
sat_mode = sys.argv[3] if len(sys.argv) > 3 else 'datasheet'
res = []
for f in sorted(glob.glob(sys.argv[2] + '/*.json')):
    log = json.load(open(f))
    if log['length'] <= 0: continue
    pend = Pendulum(log)
    spec = pend.build_spec('pendulum', q_offset=bam['q_offset'])
    j = spec.joint('pendulum'); j.armature = mj['armature']; j.frictionloss = mj['frictionloss']; j.damping = mj['damping']
    m = spec.compile(); d = mujoco.MjData(m); dt = log['dt']; m.opt.timestep = dt / 4
    E = log['entries']; q = np.array([e['position'] for e in E]); g = np.array([e['goal_position'] for e in E])
    en = np.array([e['torque_enable'] for e in E])
    kp = mj['kp'] * log['kp'] / 32.0; kd = mj['kd']
    if sat_mode == 'datasheet':
        sat, w0 = mj['saturation_effort'], mj['velocity_limit']
    else:
        sat = mj['tau_stall_bam_extrapolado']; w0 = sat / kd
    lag = int(round(bam['command_delay'] / dt))
    d.qpos[0] = q[0]; d.qvel[0] = 0; sim = [q[0]]
    for k in range(1, len(E)):
        gk = g[max(0, k - 1 - lag)]
        for _ in range(4):
            qq, w = d.qpos[0], d.qvel[0]
            if en[k - 1]:
                tau = kp * (gk - qq) - kd * w
                tau = np.clip(tau, sat * (-1 - w / w0), sat * (1 - w / w0))
            else:
                tau = 0.0
            d.qfrc_applied[0] = tau; mujoco.mj_step(m, d)
        sim.append(d.qpos[0])
    res.append(np.mean(np.abs(np.array(sim) - q)))
print(f'{sys.argv[2]}: MAE MuJoCo = {1000*np.mean(res):.1f} +- {1000*np.std(res):.1f} mrad  (n={len(res)}, saturacion={sat_mode})')
