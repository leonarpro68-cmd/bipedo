"""Convierte el modelo BAM m1 del STS3215 12 V en parametros de MuJoCo / mjlab."""
import json, sys
bam = json.load(open(sys.argv[1])); out = sys.argv[2]
VIN = 12.0; KP_FW = 32; ERROR_GAIN = 0.166; MAX_PWM = 0.97     # firmware Feetech (BAM, osciloscopio)
kt, R = bam['kt'], bam['R']
kp = (kt / R) * VIN * KP_FW * ERROR_GAIN * bam['error_gain_ratio']   # N m / rad
kd_emf = kt * kt / R                                                 # N m s / rad (fuerza contraelectromotriz)
tau_bam = (kt / R) * VIN * MAX_PWM                                   # extrapolado, no observado en los logs
TAU_DATASHEET = 30 * 0.0980665                                       # 30 kg.cm @ 12 V
W0_DATASHEET = 3.14159 / 3 / 0.222                                   # 0.222 s / 60 deg @ 12 V
res = {
 'fuente': 'BAM m1 ajustado con 97 logs publicos del STS3215 12V (T-K-233/bam, release sts3215-12v-bam-data-v1), validacion con kp=8',
 'bam_m1': bam,
 'firmware': {'vin': VIN, 'P_coefficient': KP_FW, 'error_gain': ERROR_GAIN, 'max_pwm': MAX_PWM},
 'mujoco': {
   'kp': kp, 'kd': kd_emf,
   'armature': bam['armature'], 'frictionloss': bam['friction_base'], 'damping': bam['friction_viscous'],
   'saturation_effort': TAU_DATASHEET, 'velocity_limit': W0_DATASHEET, 'effort_limit': TAU_DATASHEET,
   'tau_stall_bam_extrapolado': tau_bam, 'command_delay_s': bam['command_delay'],
 },
 'validacion_mujoco_mrad': {'bam_referencia_val': 31.8, 'bam_referencia_train': 21.7,
     'mujoco_con_saturacion_hoja_val': 25.9, 'mujoco_con_saturacion_hoja_train': 29.0,
     'mujoco_con_saturacion_bam_val': 31.7, 'mujoco_con_saturacion_bam_train': 22.1},
 'notas': ['kp y kd salen del regimen lineal, que si esta en los datos.',
           'El par de saturacion no se observa en los logs (pendulo <1 N m): se usa el de la hoja de datos (2.94 N m) y la velocidad en vacio de la hoja (4.72 rad/s). Es conservador: el BAM extrapola %.2f N m.' % tau_bam]
}
json.dump(res, open(out, 'w'), indent=1)
print(json.dumps(res['mujoco'], indent=1))
