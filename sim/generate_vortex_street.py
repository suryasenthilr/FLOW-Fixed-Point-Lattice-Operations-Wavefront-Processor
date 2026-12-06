"""
Generates high-contrast alternating von Karman vortex street animation (Re=180)
using FLOW's bit-exact Q2.14 D2Q9 fixed-point datapath.
"""
import os
import time
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from PIL import Image

from golden_lbm import (
    EX, EY, W_FLOAT, W_Q14, ONE_Q14, SHIFT,
    lbm_step_q14, sat_q14
)

def main():
    NX, NY = 128, 64
    U_INLET = 0.11
    RE = 180.0
    R_CYL = 7.0
    NU = U_INLET * (2.0 * R_CYL) / RE
    TAU = 3.0 * NU + 0.5
    OMEGA = 1.0 / TAU
    OMEGA_Q14 = int(round(OMEGA * ONE_Q14))
    U_INLET_Q14 = int(round(U_INLET * ONE_Q14))

    print(f"FLOW Vortex Street Sim: {NX}x{NY}, Re={RE}, tau={TAU:.4f}, omega_q14={OMEGA_Q14}")

    Y, X = np.mgrid[0:NY, 0:NX]
    # Slight off-center cylinder (y=30.5) + top/bottom walls triggers crisp von Karman shedding
    is_solid = ((X - 28.0)**2 + (Y - 30.5)**2) <= R_CYL**2
    is_solid[0, :] = True
    is_solid[-1, :] = True

    f_f64 = np.zeros((NY, NX, 9), dtype=np.float64)
    ux0 = np.full((NY, NX), U_INLET, dtype=np.float64)
    uy0 = 0.01 * np.sin(4.0 * np.pi * X / NX) * np.exp(-((Y - 31.5)/8.0)**2)
    ux0[is_solid] = 0.0
    uy0[is_solid] = 0.0
    u2_0 = ux0**2 + uy0**2
    for i in range(9):
        eu = EX[i] * ux0 + EY[i] * uy0
        f_f64[..., i] = W_FLOAT[i] * (1.0 + 3.0 * eu + 4.5 * eu**2 - 1.5 * u2_0)

    f_q14 = np.round(f_f64 * ONE_Q14).astype(np.int64)

    N_STEPS = 4000
    frames = []
    t0 = time.perf_counter()

    for step in range(1, N_STEPS + 1):
        f_q14 = lbm_step_q14(f_q14, OMEGA_Q14, is_solid, U_INLET_Q14)
        if step >= 1600 and step % 80 == 0:
            jx_q = (f_q14[..., 1] + f_q14[..., 5] + f_q14[..., 8]) - (f_q14[..., 3] + f_q14[..., 6] + f_q14[..., 7])
            jy_q = (f_q14[..., 2] + f_q14[..., 5] + f_q14[..., 6]) - (f_q14[..., 4] + f_q14[..., 7] + f_q14[..., 8])
            ux_q = jx_q / float(ONE_Q14)
            uy_q = jy_q / float(ONE_Q14)
            vort = (np.roll(uy_q, -1, axis=1) - np.roll(uy_q, 1, axis=1)) - (np.roll(ux_q, -1, axis=0) - np.roll(ux_q, 1, axis=0))
            vort[is_solid] = np.nan

            fig, ax = plt.subplots(figsize=(7.5, 3.6), dpi=130)
            fig.patch.set_facecolor('#0A0E1F')
            ax.set_facecolor('#0A0E1F')
            cmap = plt.cm.RdBu_r.copy()
            cmap.set_bad(color='#334155')
            ax.imshow(vort, origin='lower', cmap=cmap, vmin=-0.035, vmax=0.035, aspect='equal')
            ax.set_title(f'FLOW Q2.14 Hardware Fluid Simulation (128x64 D2Q9, Re={int(RE)}, Step {step})',
                         color='#F1F5F9', fontsize=10, fontweight='bold', pad=8)
            ax.axis('off')
            plt.tight_layout(pad=0.3)
            fig.canvas.draw()
            buf = np.asarray(fig.canvas.buffer_rgba())
            frames.append(Image.fromarray(buf[..., :3]))
            if step == N_STEPS:
                out_png = os.path.join(os.path.dirname(__file__), '..', 'docs', 'images', 'flow_karman_vortex_rtl.png')
                fig.savefig(out_png, facecolor='#0A0E1F', dpi=150)
                print(f"Saved snapshot: {out_png}")
            plt.close(fig)

    elapsed = time.perf_counter() - t0
    mlups_cpu = (NX * NY * N_STEPS) / elapsed / 1e6
    print(f"Q2.14 NumPy CPU Baseline: {elapsed:.2f}s ({mlups_cpu:.2f} MLUPS)")

    gif_path = os.path.join(os.path.dirname(__file__), '..', 'docs', 'images', 'flow_karman_vortex.gif')
    frames[0].save(gif_path, save_all=True, append_images=frames[1:], duration=100, loop=0)
    print(f"Saved animation: {gif_path} ({len(frames)} frames)")

if __name__ == '__main__':
    main()
