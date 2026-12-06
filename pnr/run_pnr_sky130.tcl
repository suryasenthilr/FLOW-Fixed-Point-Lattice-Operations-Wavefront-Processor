# ============================================================================
# OpenROAD RTL-to-GDSII Physical Design Script: FLOW Full-Scale (K=4, GRID_W=64)
# Target PDK: SkyWater 130nm High-Density (sky130hd)
# ============================================================================

set proj_dir "/mnt/c/Users/surya/OneDrive/Documents/COLLEGE_RESEARCH/flow-processor"
set plat_dir "/opt/orfs/flow/platforms/sky130hd"

# 1. Load SKY130HD Tech LEF & Standard Cell Merged LEF
read_lef "$plat_dir/lef/sky130_fd_sc_hd.tlef"
read_lef "$plat_dir/lef/sky130_fd_sc_hd_merged.lef"

# 2. Load SKY130HD Typical Corner Liberty (1.80V, 25C)
read_liberty "$plat_dir/lib/sky130_fd_sc_hd__tt_025C_1v80.lib"

# 3. Read Synthesized Netlist & Timing Constraints
read_verilog "$proj_dir/synth/flow_sky130_netlist.v"
link_design flow_top
read_sdc "$proj_dir/pnr/constraint_sky130.sdc"

# Exclude probe and lpflow cells
set_dont_use {sky130_fd_sc_hd__probe_p_8 sky130_fd_sc_hd__probec_p_8 *lpflow*}

# 4. Floorplan & Tracks (42% utilization for 5-metal-layer SKY130 routing headroom)
initialize_floorplan -utilization 42 -aspect_ratio 1.0 -core_space 10.0 -site unithd
source "$plat_dir/make_tracks.tcl"

# 5. Distribute I/O Pins Evenly Across Boundaries + Tapcells
place_pins -hor_layers met3 -ver_layers met2
tapcell -distance 14 -tapcell_master sky130_fd_sc_hd__tapvpwrvgnd_1

# 6. Power Distribution Network (met1 rails, met4 vertical, met5 horizontal)
source "$plat_dir/pdn.tcl"
pdngen

# 7. RC Parasitics & Routing Layers (met1-met5)
source "$plat_dir/setRC.tcl"
set_routing_layers -signal met1-met5 -clock met3-met5
set_global_routing_layer_adjustment met1 0.80
set_global_routing_layer_adjustment met2-met5 0.15

# 8. Uniform Global Placement & Legalization
global_placement -density 0.45 -routability_driven
detailed_placement

# 9. Slew/Cap Repair & Clock Tree Synthesis (CTS)
estimate_parasitics -placement
repair_design
clock_tree_synthesis -root_buf sky130_fd_sc_hd__clkbuf_8 -buf_list {sky130_fd_sc_hd__clkbuf_1 sky130_fd_sc_hd__clkbuf_2 sky130_fd_sc_hd__clkbuf_4 sky130_fd_sc_hd__clkbuf_8}
detailed_placement

# 10. Setup & Hold Timing Closure
estimate_parasitics -placement
repair_timing -setup -hold
detailed_placement
write_db "$proj_dir/pnr/flow_sky130_placed.odb"

# 11. Global & Detailed Routing
global_route -congestion_iterations 60 -allow_congestion
write_db "$proj_dir/pnr/flow_sky130_pre_drt.odb"
detailed_route -output_drc "$proj_dir/pnr/route_drc_sky130.rpt"

# 12. Decap/Filler Insertion & Final Signoff
filler_placement {sky130_fd_sc_hd__fill_1 sky130_fd_sc_hd__fill_2 sky130_fd_sc_hd__fill_4 sky130_fd_sc_hd__fill_8}
estimate_parasitics -global_routing

puts "=== SIGNOFF TIMING (WNS / TNS) ==="
report_wns
report_tns
report_checks -path_delay max -fields {slew cap input_pins nets fanout} -digits 3
report_checks -path_delay min -digits 3

puts "=== SIGNOFF POWER ==="
report_power

puts "=== SIGNOFF DESIGN AREA ==="
report_design_area

# 13. Export OpenROAD Database & DEF
write_db  "$proj_dir/pnr/flow_sky130.odb"
write_def "$proj_dir/pnr/flow_sky130.def"

puts "FLOW Full-Scale SKY130HD OpenROAD PnR Complete!"
exit
