@echo off
setlocal
if not exist "D:\python\pythonw.exe" exit /b 1
start "" "D:\python\pythonw.exe" -B "%~dp0pc_remote\keyboard_drive.py"
