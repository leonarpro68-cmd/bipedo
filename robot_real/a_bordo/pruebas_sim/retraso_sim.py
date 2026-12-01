import sys, json, numpy as np
sys.path.insert(0, "/home/leo/bipedo/repo/robot_real/a_bordo"); sys.path.insert(0, sys.argv[2])
from giro2 import Sim2, Controlador, pol, art, cfg
def lag(o, q):
    o = o - o.mean(); q = q - q.mean()
    c = [np.corrcoef(o[:len(o) - L], q[L:])[0, 1] for L in range(0, 40)]
    L = int(np.argmax(c))
    if 0 < L < 39: L = L + 0.5 * (c[L - 1] - c[L + 1]) / (c[L - 1] - 2 * c[L] + c[L + 1])
    return L * 20, max(c)
for ret in (5, 40):
    sim = Sim2(art, pol.home, {"x": "-y", "y": "+x", "z": "+z"}, retraso_ms=ret)
    ctrl = Controlador(sim, sim, pol, art, cfg); ctrl.factor = 1.0
    O, Q = [], []
    for k in range(900):
        ev = {"X"} if k == 0 else ({"R1"} if k == 160 else set())
        q = sim.d.qpos[sim.qa].copy()   # se lee ANTES de escribir, como a bordo
        ctrl.ciclo(ev, (0.12 / 0.35, 0, 0) if ctrl.estado == "CAMINAR" else (0, 0, 0))
        sim.avanzar(0.02)
        if ctrl.estado == "CAMINAR" and ctrl.paso > 100: O.append(sim.obj.copy()); Q.append(q)
    O, Q = np.array(O), np.array(Q)
    r = [lag(O[:, i], Q[:, i]) for i in range(12)]
    print("sim retraso bus %d ms:" % ret, " ".join("%s %.0f" % (n.replace("_joint", "")[:10], l) for n, (l, c) in zip(pol.nombres, r)), " mediana %.0f ms" % np.median([l for l, c in r]))
