import numpy as np, trimesh
RHO_PLA=1.24e-3; RHO_TPU=1.21e-3   # g/mm3
T_SHELL=0.85; INFILL=0.10
SERVO_CUERPO_G=50.0; SERVO_ROTOR_G=5.0
ELECTRONICA_G={'Electronica_Bateria':350.0,'Electronica_Pi5':62.0,'Electronica_Convertidor':35.0,
               'Electronica_URT2':20.0,'Electronica_IMU':3.0}
def shell_props(m, rho, t=T_SHELL, infill=INFILL):
    """masa [g], com [mm], inercia [g mm2] de una pieza FDM: cascara de espesor t + relleno"""
    V=abs(m.volume); A=m.area
    Vs=min(V, A*t)                                   # volumen de cascara
    ms=rho*Vs; mi=rho*infill*(V-Vs); M=ms+mi
    # relleno: solido uniforme
    c_sol=m.center_mass; I_sol=m.moment_inertia*(1.0/ max(m.mass,1e-12))   # por unidad de masa (trimesh density=1 -> mass=V)
    I_sol=m.moment_inertia/V                         # [mm2] por gramo
    # cascara: masa distribuida por area en los triangulos
    tc=m.triangles_center; w=m.area_faces/A
    c_sh=(tc*w[:,None]).sum(0)
    d=tc-c_sh; I_sh=np.eye(3)*(w*(d**2).sum(1)).sum()-(d.T*w)@d   # por gramo
    com=(ms*c_sh+mi*c_sol)/M
    def shift(I,c,mass):   # inercia de masa 'mass' en c, llevada a com
        r=c-com; return I*mass+mass*(np.eye(3)*r@r-np.outer(r,r))
    I=shift(I_sh,c_sh,ms)+shift(I_sol,c_sol,mi)
    if Vs>=V-1e-9:   # pieza toda cascara: usar solido (mas exacto que puntos en la superficie)
        com=c_sol; I=I_sol*M
    return M, com, I
def solid_props(m, mass):
    V=abs(m.volume); return mass, m.center_mass, m.moment_inertia/V*mass
