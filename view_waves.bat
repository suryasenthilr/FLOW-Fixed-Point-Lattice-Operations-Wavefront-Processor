@echo off
echo Launching GTKWave for FLOW Simulation Waveform...
wsl bash -c "export DISPLAY=:0; export WAYLAND_DISPLAY=wayland-0; export XDG_RUNTIME_DIR=/mnt/wslg/runtime-dir; cd /mnt/c/Users/surya/OneDrive/Documents/COLLEGE_RESEARCH/flow-processor && gtkwave sim/flow.vcd"
pause
