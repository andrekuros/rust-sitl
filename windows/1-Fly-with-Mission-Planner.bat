@echo off
rem rust-sitl: ArduCopter (real firmware) + Rust physics, fly it from Mission Planner / QGroundControl.
rem Opens the 3D view in your browser. Close the two windows to stop.
cd /d "%~dp0"
if not exist sim-work mkdir sim-work
start "rust-sitl physics" bin\json_hover.exe --model sitl --web 127.0.0.1:8080
cd sim-work
start "ArduCopter SITL" ..\ardupilot\ArduCopter.elf.exe --model JSON --home -23.2096,-45.8758,600,0 --defaults ../params/copter.parm,../params/quad_x.parm --serial0 udpclient:127.0.0.1:14550
timeout /t 3 /nobreak >nul
start "" http://127.0.0.1:8080/
echo.
echo  Simulator running. Connect Mission Planner or QGroundControl to UDP 14550
echo  (both listen there by default), then arm and take off in GUIDED or LOITER.
echo  3D view: http://127.0.0.1:8080/
echo.
pause
