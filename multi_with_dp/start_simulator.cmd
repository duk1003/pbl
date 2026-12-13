@echo off
setlocal
set "GRID_SERVER=%~dp0serve.py"
set "INSTALLED_PYTHON=%LOCALAPPDATA%\Python\bin\python.exe"

if exist "%INSTALLED_PYTHON%" goto installed
py -3 -c "import sys; sys.exit(sys.version_info < (3, 10))" >nul 2>&1
if not errorlevel 1 goto launcher
python -c "import sys; sys.exit(sys.version_info < (3, 10))" >nul 2>&1
if not errorlevel 1 goto on_path
echo Python 3.10 or later is required.
pause
exit /b 1

:installed
"%INSTALLED_PYTHON%" -B "%GRID_SERVER%" --open
goto result

:launcher
py -3 -B "%GRID_SERVER%" --open
goto result

:on_path
python -B "%GRID_SERVER%" --open

:result
if errorlevel 1 (
    pause
    exit /b 1
)

exit /b 0
