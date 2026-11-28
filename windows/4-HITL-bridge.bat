@echo off
rem rust-sitl: hardware-in-the-loop. Physics for a flight controller flashed with the
rem CubeOrange-SimOnHW-Embed firmware, over a serial port (USB-serial adapter on TELEM1).
rem PROPS OFF: in Simulation-on-Hardware the outputs can still drive real ESCs.
cd /d "%~dp0"
set /p PORT=Serial port of the board (for example COM5):
set /p BAUD=Baud rate [2000000]:
if "%BAUD%"=="" set BAUD=2000000
bin\hitl_bridge.exe --serial %PORT% --baud %BAUD% --web 127.0.0.1:8080
pause
