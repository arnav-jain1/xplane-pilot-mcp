@echo off
setlocal
pushd "%~dp0"
if errorlevel 1 exit /b 1
set "mode="
if /i "%~1"=="--console" set "mode=--console"
if exist ".local\venv\Scripts\python.exe" (
    ".local\venv\Scripts\python.exe" -I -B -c "import sys, venv; sys.exit(sys.version_info < (3,11))" >nul 2>&1
    if not errorlevel 1 goto installed
)
py -3 -I -B -c "import sys, venv; sys.exit(sys.version_info < (3,11))" >nul 2>&1
if not errorlevel 1 goto pylauncher
python -I -B -c "import sys, venv; sys.exit(sys.version_info < (3,11))" >nul 2>&1
if not errorlevel 1 goto pythonpath
echo Install Python 3.12 for Windows with pip, then open Start.cmd again.
echo https://www.python.org/downloads/windows/
pause
popd
exit /b 1
:installed
".local\venv\Scripts\python.exe" -I -B launcher.py %mode%
goto finished
:pylauncher
py -3 -I -B launcher.py %mode%
goto finished
:pythonpath
python -I -B launcher.py %mode%
:finished
set "result=%ERRORLEVEL%"
if not "%result%"=="0" pause
popd
exit /b %result%
