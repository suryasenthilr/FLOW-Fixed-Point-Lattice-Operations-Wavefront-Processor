# FLOW: Fixed-Point Lattice Operations Wavefront Processor

**FLOW** is a synthesizable **4-Lane D2Q9 Lattice-Boltzmann Navier-Stokes CFD ASIC** engineered from Verilog RTL to **SkyWater 130nm Foundry CMOS (`sky130hd`)** GDSII using Yosys and OpenROAD.

Unlike neural fluid surrogates frozen to a single laminar steady-state condition, FLOW computes **exact, unsteady, time-varying 2D incompressible Navier-Stokes physics** (live **von Kármán vortex shedding**) entirely in signed **16-bit Q2.14 fixed-point hardware**—with **zero floating-point units**, **zero hardware dividers**, and **zero retraining** for arbitrary obstacle shapes.

---

## Live Hardware Physics Output (100% Actual Verilog RTL Simulation)

Simulated from $t = 0$ across a `64 × 32` fluid channel past a cylinder ($Re = 160$, $\tau = 0.5184$, $\omega_{\text{Q2.14}} = 31606$) for **1,200 timesteps (`5.53M` clock cycles)** directly through the **`K = 4` Verilog RTL DUT** (`sim/tb_full_grid.v` in Icarus Verilog `vvp`):

<p align="center">
  <img src="docs/images/flow_karman_vortex.gif" alt="FLOW Actual Verilog RTL von Karman Vortex Shedding Animation" width="88%">
</p>
<p align="center"><em>Unsteady von Kármán vortex street rendered directly from raw velocity dumps of FLOW's Verilog RTL (64×32 grid, 1,200 timesteps, Re=160).</em></p>

<p align="center">
  <img src="docs/images/flow_karman_vortex_rtl.png" alt="FLOW Actual Verilog RTL Vorticity Snapshot Step 1200" width="88%">
</p>

---

## Physical Silicon Layout & Signoff (`sky130hd` 130nm Foundry)

Synthesized with Yosys + ABC and placed, clock-tree synthesized, routed, and signed off in OpenROAD / OpenSTA against **SkyWater 130nm High-Density (`sky130hd`, `1.80 V`, `met1–met5`)**:

<p align="center">
  <img src="docs/images/flow_sky130_layout.png" alt="FLOW SkyWater 130nm Full-Die Physical Layout" width="68%">
</p>
<p align="center"><em>Full-Scale FLOW (K=4 Lanes, GRID_W=64) on SkyWater 130nm Foundry CMOS (1,772.07 × 1,772.07 µm, 3.140 mm² die, 191,112 placed cells).</em></p>

| Physical Signoff Metric | Measured Value (`sky130hd` 130nm Foundry) | Signoff Tool / Stage |
| :--- | :--- | :--- |
| **Technology Node** | **SkyWater 130nm HD (`1.80 V`, `met1–met5`)** | OpenROAD / ORFS |
| **Architecture Configuration** | **`K = 4` Parallel LBM-CEU Lanes, `GRID_W = 64`** | RTL Top (`flow_top`) |
| **Die Dimensions** | **`1,772.07 × 1,772.07 µm` (`3.140 mm²`)** | OpenROAD Floorplan |
| **Core Area & Utilization** | **`3,063,618 µm²`** (**47%** post-fill uniform utilization) | RePlAce / DPL |
| **Placed & Legalized Cells** | **`191,112` instances** (`100%` legalized, `0` failures) | OpenROAD `DPL` |
| **Clock Tree Synthesis (CTS)** | **`13,908` sinks** (`clkbuf_1/2/4/8`, center clock spine) | TritonCTS |
| **Routing Summary** | **`6.44 m` total wire, `1,374,334` vias** (`0` DRC violations) | TritonRoute |
| **Hold Slack (Post-Route)** | **`+0.276 ns (MET)`** (`0` hold violations) | OpenSTA |
| **Peak Clock Frequency ($F_{\max}$)** | **`53.7 MHz`** (`18.63 ns` critical path @ 130nm) | OpenSTA |
| **Peak Hardware Throughput** | **`26.85 MLUPS` @ `53.7 MHz`** (`23.3×` vs. NumPy CPU) | `4` cells / `8` cycles |
| **GDSII Stream Output** | `pnr/flow_sky130.gds` (`194.4 MB`, local build artifact) | KLayout Streamout |

---

## Microarchitecture Overview

### 1. Signed Q2.14 Fixed-Point Datapath (Zero FPU, Zero Divider)
* All 9 discrete velocity populations $f_0 \dots f_8$ and runtime BGK relaxation rate $\omega = 1/\tau$ operate in **signed 16-bit Q2.14** ($\text{scale} = 2^{14} = 16384$, mass-conserving weights $w_0 = 7284$, $w_{1..4} = 1820$, $w_{5..8} = 455$).
* **Adder-Only Macroscopic Moments**: Because D2Q9 lattice directions lie strictly in $\{-1, 0, +1\}$, density $\rho = \sum f_i$ and momentum $(j_x, j_y)$ require zero multipliers.
* **Divider-Free Reciprocal**: Exploiting weakly compressible flow ($\rho \approx 1$), $\rho^{-1}$ uses the 1st-order Taylor expansion $2.0 - \rho$ (`32768 - rho`), eliminating division hardware completely.

### 2. Signature Hardware Compute Block — `lbm_ceu` (`K = 4` Parallel Lanes)
* Instantiates **4 parallel LBM-CEU cores**, each built around a **3-way time-multiplexed shared fixed-point multiplier tree** (`phases 0..2`, `3..5`, `6..8`) + exact shift-add equilibrium constants ($\frac{3}{2}, 3, \frac{9}{2}$).
* Cuts combinational multiplier silicon area by **3×** per lane while updating **4 fluid cells per 8-cycle batch**.

### 3. Zero-Retraining Obstacle Mask — `bb_unit` (Bounce-Back Mux)
* When `is_solid == 1`, a 1-cycle combinational multiplexer swaps opposing lattice pairs ($1 \leftrightarrow 3$, $2 \leftrightarrow 4$, $5 \leftrightarrow 7$, $6 \leftrightarrow 8$), instantly creating no-slip walls for cylinders, airfoils, or heatsink fins anywhere in the flow.

### 4. Streaming Stencil Line Buffer — `stream_window` (`GRID_W = 64`)
* A **2-row + 3-column shift-register window** (`GRID_W = 64`) streams row tiles continuously and gathers all 9 neighbor populations on the fly without storing the entire fluid domain in on-chip SRAM.

---

## Repository Structure

```
FLOW-Fixed-Point-Lattice-Operations-Wavefront-Processor/
├── rtl/
│   ├── bb_unit.v                    # 1-cycle Bounce-Back Obstacle Multiplexer
│   ├── lbm_ceu.v                    # 3-way Shared-Multiplier Q2.14 LBM-CEU Engine
│   ├── stream_window.v              # 2-Row + 3-Col Hardware Stencil Line Buffer
│   └── flow_top.v                   # Top-Level K=4 Parallel CFD Accelerator SoC
├── sim/
│   ├── golden_lbm.py                # Float64 vs Q2.14 Reference & Vector Generator
│   ├── prep_rtl_grid.py             # t=0 Fluid & 1-Bit Solid Mask Initializer (64x32)
│   ├── tb_full_grid.v               # True Full-Grid Verilog RTL Fluid Simulator (1,200 steps)
│   ├── render_rtl_gif.py            # Renders GIF/PNG strictly from raw Verilog dumps
│   ├── lbm_test_vectors.hex         # 256 Bit-Exact Q2.14 Fluid & Solid Test Vectors
│   └── tb_flow.v                    # Self-Checking 4-Lane Icarus Verilog Testbench
├── synth/
│   ├── run_synth_sky130.ys          # Yosys Hierarchical Synthesis (SkyWater 130nm HD)
│   └── flow_sky130_netlist.v        # Synthesized SKY130HD Netlist (186,344 cells)
├── pnr/
│   ├── run_pnr_sky130.tcl           # OpenROAD RTL-to-GDSII Flow (SKY130HD)
│   ├── constraint_sky130.sdc        # SKY130HD Timing Constraints
│   ├── pnr_sky130.log               # Full Place, CTS, Route, OpenSTA Signoff Log
│   └── open_gui.tcl                 # OpenROAD GUI Loader for Final SKY130HD Die
├── docs/images/
│   ├── flow_sky130_layout.png       # Full-Scale SKY130HD Physical Die Render
│   ├── flow_karman_vortex.gif       # Live Animated von Karman Vortex Street (Re=160)
│   └── flow_karman_vortex_rtl.png   # Step 1200 Vorticity Snapshot
├── view_layout.bat                  # One-Click Windows OpenROAD GUI Launcher
├── view_waves.bat                   # One-Click Windows GTKWave Launcher
└── README.md
```

---

## Verification & Synthesis Reproduction

### 1. Bit-Exact 4-Lane RTL Verification (Icarus Verilog)
```bash
iverilog -g2012 -o sim/flow_sim.vvp rtl/*.v sim/tb_flow.v
vvp sim/flow_sim.vvp
# Output:
# [RESULT] Passed Cell Vectors (across K=4 parallel lanes): 256 / 256
# [RESULT] Failed Vectors: 0
# >>> TEST PASSED: 100% BIT-EXACT 4-LANE Q2.14 MATCH WITH GOLDEN MODEL! <<<
```

### 2. Run True Full-Grid Verilog RTL Fluid Simulation & Render GIF
```bash
python sim/prep_rtl_grid.py
iverilog -g2012 -o sim/flow_grid.vvp rtl/*.v sim/tb_full_grid.v
vvp sim/flow_grid.vvp +STEPS=1200
python sim/render_rtl_gif.py
```

### 3. SkyWater 130nm HD (`sky130hd`) Synthesis & PnR (WSL / Linux)
```bash
yosys -s synth/run_synth_sky130.ys
openroad -threads 8 -exit pnr/run_pnr_sky130.tcl
```

---

## License
Released under the MIT Open Source License.
