"""
FLOW Golden Reference Model: D2Q9 Lattice-Boltzmann Method (Float64 vs. Q2.14 Fixed-Point)
Simulates unsteady 2D incompressible Navier-Stokes flow (von Karman vortex shedding past a cylinder)
and outputs bit-exact Q2.14 test vectors for RTL verification + live vortex animation.
"""

import os
import time
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from PIL import Image

# D2Q9 Lattice Constants
# Directions:
# 0: ( 0,  0)  w = 4/9
# 1: ( 1,  0)  w = 1/9    (E)
# 2: ( 0,  1)  w = 1/9    (N)
# 3: (-1,  0)  w = 1/9    (W)
# 4: ( 0, -1)  w = 1/9    (S)
# 5: ( 1,  1)  w = 1/36   (NE)
# 6: (-1,  1)  w = 1/36   (NW)
# 7: (-1, -1)  w = 1/36   (SW)
# 8: ( 1, -1)  w = 1/36   (SE)

EX = np.array([0, 1, 0, -1, 0, 1, -1, -1, 1], dtype=np.int32)
EY = np.array([0, 0, 1, 0, -1, 1, 1, -1, -1], dtype=np.int32)
OPP = np.array([0, 3, 4, 1, 2, 7, 8, 5, 6], dtype=np.int32)
W_FLOAT = np.array([4/9, 1/9, 1/9, 1/9, 1/9, 1/36, 1/36, 1/36, 1/36], dtype=np.float64)

# Q2.14 Fixed-point constants (scale = 16384 = 2^14)
SHIFT = 14
ONE_Q14 = 1 << SHIFT         # 16384
TWO_Q14 = 2 << SHIFT         # 32768
W_Q14 = np.round(W_FLOAT * ONE_Q14).astype(np.int64)
# Exact Q2.14 weights: w0=7282, w1..4=1820, w5..8=455 (sum = 7282 + 4*1820 + 4*455 = 16382)
# Adjust w0 to 7284 so sum(W_Q14) == 16384 exactly (mass conservation!)
W_Q14[0] = ONE_Q14 - np.sum(W_Q14[1:])

THREE_HALF_Q14 = int(round(1.5 * ONE_Q14))   # 24576
NINE_HALF_Q14  = int(round(4.5 * ONE_Q14))   # 73728
THREE_Q14      = 3 * ONE_Q14                 # 49152


def sat_q14(val):
    return np.clip(val, -32768, 32767).astype(np.int64)


def q14_mul(a, b):
    """Signed fixed-point multiply (Q2.14 * Q2.14 -> Q2.14) using arithmetic right shift."""
    return (a.astype(np.int64) * b.astype(np.int64)) >> SHIFT


def lbm_ceu_q14_cell(f_in, omega_q14, is_solid):
    """
    Bit-exact Q2.14 model of FLOW's LBM-CEU + BB-Unit for a grid or single cell.
    f_in: shape (..., 9), int64 in Q2.14
    omega_q14: scalar int64 in Q2.14
    is_solid: bool array shape (...), True if obstacle
    Returns f_out: shape (..., 9), int64 in Q2.14
    """
    f = f_in.astype(np.int64)

    # 1. Macroscopic moments (adders/subtractors only!)
    rho = np.sum(f, axis=-1)  # Q2.14 (~16384)
    jx = (f[..., 1] + f[..., 5] + f[..., 8]) - (f[..., 3] + f[..., 6] + f[..., 7])
    jy = (f[..., 2] + f[..., 5] + f[..., 6]) - (f[..., 4] + f[..., 7] + f[..., 8])

    # 2. Reciprocal approximation: inv_rho = 2.0 - rho in Q2.14
    inv_rho = TWO_Q14 - rho
    ux = (jx * inv_rho) >> SHIFT
    uy = (jy * inv_rho) >> SHIFT

    # 3. |u|^2 and (3/2)|u|^2 in Q2.14
    u2 = ((ux * ux) >> SHIFT) + ((uy * uy) >> SHIFT)
    u2_3_2 = (u2 * THREE_HALF_Q14) >> SHIFT
    base_term = ONE_Q14 - u2_3_2

    # 4. Equilibrium and BGK collision for all 9 directions
    f_out = np.empty_like(f)
    for i in range(9):
        eu = EX[i] * ux + EY[i] * uy
        eu_3 = 3 * eu
        eu2 = (eu * eu) >> SHIFT
        eu2_9_2 = (eu2 * NINE_HALF_Q14) >> SHIFT

        poly = base_term + eu_3 + eu2_9_2
        rho_poly = (rho * poly) >> SHIFT
        feq = (W_Q14[i] * rho_poly) >> SHIFT

        # BGK relaxation: f_out = f - omega * (f - feq)
        diff = f[..., i] - feq
        relax = (omega_q14 * diff) >> SHIFT
        f_out[..., i] = sat_q14(f[..., i] - relax)

    # 5. Bounce-Back Unit (BB-Unit): 1-cycle mux reflection for solid cells
    f_bb = f[..., OPP]
    if np.ndim(is_solid) == 0:
        if is_solid:
            f_out = f_bb
    else:
        mask = is_solid[..., None]
        f_out = np.where(mask, f_bb, f_out)

    return f_out


def lbm_step_float64(f, omega, is_solid, u_inlet):
    """Reference float64 D2Q9 step for accuracy comparison."""
    # Collision
    rho = np.sum(f, axis=-1)
    jx = np.sum(f * EX, axis=-1)
    jy = np.sum(f * EY, axis=-1)
    ux = jx / np.maximum(rho, 1e-12)
    uy = jy / np.maximum(rho, 1e-12)
    u2 = ux**2 + uy**2

    feq = np.empty_like(f)
    for i in range(9):
        eu = EX[i] * ux + EY[i] * uy
        feq[..., i] = W_FLOAT[i] * rho * (1.0 + 3.0 * eu + 4.5 * eu**2 - 1.5 * u2)

    f_col = f - omega * (f - feq)
    f_col[is_solid] = f[is_solid][:, OPP]

    # Streaming
    f_next = np.empty_like(f_col)
    for i in range(9):
        f_next[..., i] = np.roll(np.roll(f_col[..., i], EX[i], axis=1), EY[i], axis=0)

    # Left inlet (y = 1..NY-2): equilibrium inflow (rho=1.0, ux=u_inlet, uy=0)
    u2_in = u_inlet ** 2
    for i in range(9):
        eu_in = EX[i] * u_inlet
        f_next[1:-1, 0, i] = W_FLOAT[i] * (1.0 + 3.0 * eu_in + 4.5 * eu_in**2 - 1.5 * u2_in)

    # Right outlet (y = 1..NY-2): Neumann zero-gradient
    f_next[1:-1, -1, :] = f_next[1:-1, -2, :]
    return f_next


def lbm_step_q14(f, omega_q14, is_solid, u_inlet_q14):
    """Full Q2.14 D2Q9 step matching FLOW hardware datapath."""
    f_col = lbm_ceu_q14_cell(f, omega_q14, is_solid)

    # Streaming
    f_next = np.empty_like(f_col)
    for i in range(9):
        f_next[..., i] = np.roll(np.roll(f_col[..., i], EX[i], axis=1), EY[i], axis=0)

    # Left inlet (y = 1..NY-2): equilibrium inflow in Q2.14
    u2_in_q14 = (u_inlet_q14 * u_inlet_q14) >> SHIFT
    u2_term_q14 = ONE_Q14 - ((u2_in_q14 * THREE_HALF_Q14) >> SHIFT)
    for i in range(9):
        eu_in = EX[i] * u_inlet_q14
        eu2_in = (eu_in * eu_in) >> SHIFT
        poly_in = u2_term_q14 + 3 * eu_in + ((eu2_in * NINE_HALF_Q14) >> SHIFT)
        f_next[1:-1, 0, i] = sat_q14((W_Q14[i] * poly_in) >> SHIFT)

    # Right outlet (y = 1..NY-2): copy neighbor column
    f_next[1:-1, -1, :] = f_next[1:-1, -2, :]
    return f_next


def run_simulation():
    NX, NY = 128, 64
    U_INLET = 0.08
    RE = 120.0
    R_CYL = 6.0
    NU = U_INLET * (2.0 * R_CYL) / RE
    TAU = 3.0 * NU + 0.5
    OMEGA = 1.0 / TAU

    OMEGA_Q14 = int(round(OMEGA * ONE_Q14))
    U_INLET_Q14 = int(round(U_INLET * ONE_Q14))

    print(f"Grid: {NX}x{NY}, Re={RE}, tau={TAU:.4f}, omega={OMEGA:.4f} (Q2.14={OMEGA_Q14})")

    # Build obstacle mask: cylinder at (32, 32) + top/bottom channel walls
    Y, X = np.mgrid[0:NY, 0:NX]
    is_solid = ((X - 30.0)**2 + (Y - 31.5)**2) <= R_CYL**2
    is_solid[0, :] = True
    is_solid[-1, :] = True

    # Initialize both float64 and Q2.14 grids with small perturbation for fast vortex onset
    f_f64 = np.zeros((NY, NX, 9), dtype=np.float64)
    ux0 = np.full((NY, NX), U_INLET, dtype=np.float64)
    uy0 = 0.004 * np.sin(2.0 * np.pi * X / NX) * np.exp(-((Y - 32.0)/10.0)**2)
    ux0[is_solid] = 0.0
    uy0[is_solid] = 0.0
    u2_0 = ux0**2 + uy0**2
    for i in range(9):
        eu = EX[i] * ux0 + EY[i] * uy0
        f_f64[..., i] = W_FLOAT[i] * (1.0 + 3.0 * eu + 4.5 * eu**2 - 1.5 * u2_0)

    f_q14 = np.round(f_f64 * ONE_Q14).astype(np.int64)

    N_STEPS = 2400
    SAVE_EVERY = 60
    frames = []

    t0 = time.perf_counter()
    for step in range(1, N_STEPS + 1):
        f_q14 = lbm_step_q14(f_q14, OMEGA_Q14, is_solid, U_INLET_Q14)
        f_f64 = lbm_step_float64(f_f64, OMEGA, is_solid, U_INLET)

        if step % 400 == 0 or step == N_STEPS:
            # Compute velocity error between Q2.14 and Float64
            jx_q = (f_q14[..., 1] + f_q14[..., 5] + f_q14[..., 8]) - (f_q14[..., 3] + f_q14[..., 6] + f_q14[..., 7])
            jy_q = (f_q14[..., 2] + f_q14[..., 5] + f_q14[..., 6]) - (f_q14[..., 4] + f_q14[..., 7] + f_q14[..., 8])
            ux_q = (jx_q / ONE_Q14)
            uy_q = (jy_q / ONE_Q14)

            ux_f = np.sum(f_f64 * EX, axis=-1) / np.maximum(np.sum(f_f64, axis=-1), 1e-12)
            uy_f = np.sum(f_f64 * EY, axis=-1) / np.maximum(np.sum(f_f64, axis=-1), 1e-12)

            fluid = ~is_solid
            mae = np.mean(np.abs(ux_q[fluid] - ux_f[fluid]))
            print(f"Step {step:4d}/{N_STEPS} | Q2.14 vs Float64 Velocity MAE = {mae:.6f} ({mae/U_INLET*100:.2f}% of U_in)")

        if step >= 800 and step % SAVE_EVERY == 0:
            jx_q = (f_q14[..., 1] + f_q14[..., 5] + f_q14[..., 8]) - (f_q14[..., 3] + f_q14[..., 6] + f_q14[..., 7])
            jy_q = (f_q14[..., 2] + f_q14[..., 5] + f_q14[..., 6]) - (f_q14[..., 4] + f_q14[..., 7] + f_q14[..., 8])
            ux_q = jx_q / float(ONE_Q14)
            uy_q = jy_q / float(ONE_Q14)
            # Vorticity = d(uy)/dx - d(ux)/dy
            vort = (np.roll(uy_q, -1, axis=1) - np.roll(uy_q, 1, axis=1)) - (np.roll(ux_q, -1, axis=0) - np.roll(ux_q, 1, axis=0))
            vort[is_solid] = np.nan

            fig, ax = plt.subplots(figsize=(7.5, 3.6), dpi=130)
            fig.patch.set_facecolor('#0A0E1F')
            ax.set_facecolor('#0A0E1F')
            cmap = plt.cm.RdBu_r.copy()
            cmap.set_bad(color='#1E293B')
            im = ax.imshow(vort, origin='lower', cmap=cmap, vmin=-0.03, vmax=0.03, aspect='equal')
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
    print(f"Python/NumPy CPU Baseline: {elapsed:.2f}s ({mlups_cpu:.2f} MLUPS)")

    # Save animated GIF
    gif_path = os.path.join(os.path.dirname(__file__), '..', 'docs', 'images', 'flow_karman_vortex.gif')
    frames[0].save(gif_path, save_all=True, append_images=frames[1:], duration=120, loop=0)
    print(f"Saved animation: {gif_path} ({len(frames)} frames)")

    # Generate 256 bit-exact RTL test vectors from real fluid + solid cells
    vec_path = os.path.join(os.path.dirname(__file__), 'lbm_test_vectors.hex')
    rng = np.random.default_rng(42)
    with open(vec_path, 'w') as vf:
        # Format per line: omega(4hex) solid(1hex) f0..f8(9*4hex) exp_f0..exp_f8(9*4hex)
        for k in range(256):
            y = int(rng.integers(0, NY))
            x = int(rng.integers(0, NX))
            sol = 1 if is_solid[y, x] else 0
            f_cell = f_q14[y, x]
            exp_cell = lbm_ceu_q14_cell(f_cell, OMEGA_Q14, bool(sol))
            in_hex = ''.join(f'{int(v) & 0xFFFF:04x}' for v in f_cell)
            out_hex = ''.join(f'{int(v) & 0xFFFF:04x}' for v in exp_cell)
            vf.write(f'{OMEGA_Q14 & 0xFFFF:04x}_{sol:01x}_{in_hex}_{out_hex}\n')
    print(f"Generated 256 bit-exact test vectors: {vec_path}")


if __name__ == '__main__':
    run_simulation()
