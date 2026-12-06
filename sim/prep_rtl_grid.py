"""
Prepares t=0 initial Q2.14 64x32 hex state & solid obstacle mask for full-grid Verilog RTL simulation.
"""
import os
import numpy as np
from golden_lbm import EX, EY, W_FLOAT, ONE_Q14

NX, NY = 64, 32
U_INLET = 0.14
RE = 160.0
R_CYL = 3.5
NU = U_INLET * (2.0 * R_CYL) / RE
TAU = 3.0 * NU + 0.5
OMEGA_Q14 = int(round((1.0 / TAU) * ONE_Q14))
print(f"64x32 Re={RE}, tau={TAU:.4f}, omega_q14={OMEGA_Q14}")

Y, X = np.mgrid[0:NY, 0:NX]
is_solid = ((X - 14.0)**2 + (Y - 15.2)**2) <= R_CYL**2
is_solid[0, :] = True
is_solid[-1, :] = True

f_f64 = np.zeros((NY, NX, 9), dtype=np.float64)
ux0 = np.full((NY, NX), U_INLET, dtype=np.float64)
uy0 = 0.015 * np.sin(4.0 * np.pi * X / NX) * np.exp(-((Y - 15.5)/5.0)**2)
ux0[is_solid] = 0.0
uy0[is_solid] = 0.0
u2_0 = ux0**2 + uy0**2
for i in range(9):
    eu = EX[i] * ux0 + EY[i] * uy0
    f_f64[..., i] = W_FLOAT[i] * (1.0 + 3.0 * eu + 4.5 * eu**2 - 1.5 * u2_0)

f_q14 = np.round(f_f64 * ONE_Q14).astype(np.int64)

# Force pure inflow equilibrium at x=0 (y=1..NY-2)
u2_in = U_INLET**2
for i in range(9):
    eu_in = EX[i] * U_INLET
    f_q14[1:-1, 0, i] = int(round(W_FLOAT[i] * (1.0 + 3.0 * eu_in + 4.5 * eu_in**2 - 1.5 * u2_in) * ONE_Q14))

frame_dir = os.path.join(os.path.dirname(__file__), 'rtl_frames')
os.makedirs(frame_dir, exist_ok=True)
for old in os.listdir(frame_dir):
    os.remove(os.path.join(frame_dir, old))

init_path = os.path.join(os.path.dirname(__file__), 'grid64x32_init.hex')
solid_path = os.path.join(os.path.dirname(__file__), 'grid64x32_solid.hex')

with open(init_path, 'w') as fi, open(solid_path, 'w') as fs:
    for y in range(NY):
        for x in range(NX):
            w = ''.join(f'{int(f_q14[y, x, k]) & 0xFFFF:04x}' for k in range(8, -1, -1))
            fi.write(w + '\n')
            fs.write(('1' if is_solid[y, x] else '0') + '\n')

print(f"Wrote {NX*NY} t=0 cells to grid64x32_init.hex & grid64x32_solid.hex")
