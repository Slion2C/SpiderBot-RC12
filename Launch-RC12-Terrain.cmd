@echo off
setlocal
cd /d "%~dp0"
python tools\build_model.py
if errorlevel 1 exit /b 1
start "" "D:\Webots\msys64\mingw64\bin\webotsw.exe" --mode=realtime "%~dp0worlds\terrain_lab.wbt"
