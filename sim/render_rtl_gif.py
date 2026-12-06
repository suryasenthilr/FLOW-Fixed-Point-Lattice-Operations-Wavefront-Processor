"""
Renders the TRUE hardware-simulated vorticity animation and snapshot strictly
from raw velocity fields dumped by Icarus Verilog (sim/tb_full_grid.v -> flow_top.v).
Zero Python physics computation — 100% authentic Verilog RTL output!
"""
import os
import glob
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from PIL import Image

NX, NY = 64, 32
ONE_Q14 = 16384.0

def main():
    frame_dir = os.path.join(os.path.dirname(__file__), 'rtl_frames')
    files = sorted(glob.glob(os.path.join(frame_dir, 'step_*.txt')))
    if not files:
        raise RuntimeError(f"No RTL frame dumps found in {frame_dir}")

    print(f"Rendering {len(files)} genuine Verilog RTL frames...")
    frames = []
    out_png = os.path.join(os.path.dirname(__file__), '..', 'docs', 'images', 'flow_karman_vortex_rtl.png')
    gif_path = os.path.join(os.path.dirname(__file__), '..', 'docs', 'images', 'flow_karman_vortex.gif')

    for idx, fp in enumerate(files):
        step_num = int(os.path.basename(fp).split('_')[1].split('.')[0])
        data = np.loadtxt(fp, dtype=np.int64)
        solid = data[:, 0].reshape((NY, NX)).astype(bool)
        ux = data[:, 1].reshape((NY, NX)) / ONE_Q14
        uy = data[:, 2].reshape((NY, NX)) / ONE_Q14

        # Vorticity curl(u) = duy/dx - dux/dy
        vort = (np.roll(uy, -1, axis=1) - np.roll(uy, 1, axis=1)) - (np.roll(ux, -1, axis=0) - np.roll(ux, 1, axis=0))
        vort[solid] = np.nan

        fig, ax = plt.subplots(figsize=(7.5, 3.6), dpi=130)
        fig.patch.set_facecolor('#0A0E1F')
        ax.set_facecolor('#0A0E1F')
        cmap = plt.cm.RdBu_r.copy()
        cmap.set_bad(color='#334155')
        ax.imshow(vort, origin='lower', cmap=cmap, vmin=-0.045, vmax=0.045, aspect='equal')
        ax.set_title(f'FLOW Actual Verilog RTL Hardware Output (64x32 D2Q9, Re=160, Step {step_num})',
                     color='#F1F5F9', fontsize=9.5, fontweight='bold', pad=8)
        ax.axis('off')
        plt.tight_layout(pad=0.3)
        fig.canvas.draw()
        buf = np.asarray(fig.canvas.buffer_rgba())
        frames.append(Image.fromarray(buf[..., :3]))
        if idx == len(files) - 1:
            fig.savefig(out_png, facecolor='#0A0E1F', dpi=150)
            print(f"Saved true RTL snapshot: {out_png}")
        plt.close(fig)

    frames[0].save(gif_path, save_all=True, append_images=frames[1:], duration=130, loop=0)
    print(f"Saved true RTL animation: {gif_path} ({len(frames)} frames)")

if __name__ == '__main__':
    main()
