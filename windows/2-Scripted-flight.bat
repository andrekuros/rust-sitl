@echo off
rem rust-sitl: a complete scripted flight with no ground station needed:
rem arm on an RC switch, climb, doublets, throttle steps, LAND. Watch it in the browser,
rem or connect Mission Planner to UDP 14550. Flight log: sim-work\logs\00000001.BIN
cd /d "%~dp0"
if not exist sim-work mkdir sim-work
start "rust-sitl physics (scripted)" bin\json_hover.exe --model sitl --timeline hop --web 127.0.0.1:8080
cd sim-work
start "ArduCopter SITL" ..\ardupilot\ArduCopter.elf.exe --model JSON --home -23.2096,-45.8758,600,0 -w --defaults ../params/copter.parm,../params/scenario.parm --serial0 udpclient:127.0.0.1:14550
timeout /t 3 /nobreak >nul
start "" http://127.0.0.1:8080/
echo.
echo  Scripted flight running: arms at 60 s sim time, lands at about 110 s.
echo  3D view: http://127.0.0.1:8080/
echo.
pause
