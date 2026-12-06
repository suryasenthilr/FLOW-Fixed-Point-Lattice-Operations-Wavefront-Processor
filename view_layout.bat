@echo off
echo Launching OpenROAD GUI with FLOW Nangate 45nm Layout...
wsl bash -c "export DISPLAY=:0; export WAYLAND_DISPLAY=wayland-0; export XDG_RUNTIME_DIR=/mnt/wslg/runtime-dir; openroad -gui /mnt/c/Users/surya/OneDrive/Documents/COLLEGE_RESEARCH/flow-processor/pnr/open_gui.tcl"
pause
