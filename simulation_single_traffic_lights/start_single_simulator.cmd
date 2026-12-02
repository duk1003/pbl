@echo off
setlocal
set "SINGLE_SERVER=%~dp0scheduler.py"
set "INSTALLED_PYTHON=%LOCALAPPDATA%\Python\bin\python.exe"

if exist "%INSTALLED_PYTHON%" goto installed
py -3 -c "import sys" >nul 2>&1
if not errorlevel 1 goto launcher
python -c "import sys" >nul 2>&1
if not errorlevel 1 goto on_path
echo Python 3 is required.
pause
exit /b 1

:installed
"%INSTALLED_PYTHON%" -B "%SINGLE_SERVER%" serve --open
goto result

:launcher
py -3 -B "%SINGLE_SERVER%" serve --open
goto result

:on_path
python -B "%SINGLE_SERVER%" serve --open

:result
if errorlevel 1 (
    pause
    exit /b 1
)

exit /b 0
