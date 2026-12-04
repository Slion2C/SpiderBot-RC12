@echo off
setlocal
cd /d "%~dp0"
if not defined WEBOTS_HOME set "WEBOTS_HOME=D:\Webots"
python tools\build_morph_model.py
if errorlevel 1 exit /b 1

python -c "import socket,sys; s=socket.socket(); s.settimeout(0.4); rc=s.connect_ex(('127.0.0.1',8765)); s.close(); sys.exit(0 if rc==0 else 1)"
if not errorlevel 1 (
  echo Ground station already running at http://127.0.0.1:8765/
  start "" "http://127.0.0.1:8765/"
) else (
  start "SpiderBot GCS" /MIN python tools\ground_station.py
)

set "WEBOTS_EXE=%WEBOTS_HOME%\msys64\mingw64\bin\webots.exe"
if not exist "%WEBOTS_EXE%" set "WEBOTS_EXE=%WEBOTS_HOME%\msys64\mingw64\bin\webotsw.exe"
if not exist "%WEBOTS_EXE%" set "WEBOTS_EXE=%WEBOTS_HOME%\webots.exe"
start "" "%WEBOTS_EXE%" --mode=realtime "%~dp0worlds\capstone_morph_arena.wbt"
