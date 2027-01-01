@echo off
rem Starts SignalFill without a black window. The first start installs two small packages.
cd /d "%~dp0"
if not exist signalfill.py goto unzip
set PY=python
%PY% -c "import tkinter" >nul 2>nul
if not errorlevel 1 goto packages
set PY=py -3
%PY% -c "import tkinter" >nul 2>nul
if errorlevel 1 goto nopython

:packages
%PY% -c "import serial.tools.list_ports, pynput" >nul 2>nul
if not errorlevel 1 goto start
echo Installing two small packages. This happens only once.
%PY% -m pip install --disable-pip-version-check pyserial pynput
if errorlevel 1 goto nopackages

:start
%PY% -c "import os, subprocess, sys; subprocess.Popen([os.path.join(os.path.dirname(sys.executable), 'pythonw.exe'), 'signalfill.py'])" 2>nul
if errorlevel 1 %PY% signalfill.py
exit /b

:unzip
echo Extract the ZIP file first: right-click it and choose Extract All.
pause
exit /b

:nopython
echo Python is missing. Install Python 3 from python.org, then start this file again.
pause
exit /b

:nopackages
echo The packages could not be installed. Check the internet connection, then try again.
pause
