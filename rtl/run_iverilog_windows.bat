@echo off
cd /d "%~dp0"
iverilog -g2012 -o lif_test.vvp lif_neuron.v tb_lif_neuron.v
if errorlevel 1 exit /b 1
vvp lif_test.vvp
pause
