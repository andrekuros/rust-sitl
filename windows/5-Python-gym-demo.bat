@echo off
rem rust-sitl: the Gymnasium environment on Windows (JSON backend).
rem Needs Python 3.10+:  pip install numpy gymnasium
cd /d "%~dp0"
python python\demo_gym.py --sitl ardupilot\ArduCopter.elf.exe --copter-parm params\copter.parm
pause
