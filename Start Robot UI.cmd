@echo off
setlocal
cd /d "%~dp0"
set "ROBOT_PYTHON="
if exist "%~dp0.venv\Scripts\python.exe" set "ROBOT_PYTHON=%~dp0.venv\Scripts\python.exe"
if not defined ROBOT_PYTHON for /d %%D in ("%LOCALAPPDATA%\Programs\Python\Python3*") do if exist "%%~D\python.exe" set "ROBOT_PYTHON=%%~D\python.exe"
if defined ROBOT_PYTHON (
  "%ROBOT_PYTHON%" "%~dp0scripts\robot_ui.py" %*
  goto done
)
py -3 -c "import sys" >nul 2>nul
if not errorlevel 1 (
  py -3 "%~dp0scripts\robot_ui.py" %*
  goto done
)
python -c "import sys" >nul 2>nul
if not errorlevel 1 (
  python "%~dp0scripts\robot_ui.py" %*
  goto done
)
echo Python was not found. Install Python 3.10 or newer, then install the simulation dependencies.
:done
pause
