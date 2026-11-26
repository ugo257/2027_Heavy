@echo off
wsl.exe -d Ubuntu-24.04 --cd "%~dp0." -- /home/ugo/.venvs/heavy-arm/bin/python -B sim/ideal.py --case 2
if errorlevel 1 pause
