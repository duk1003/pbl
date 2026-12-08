@echo off
setlocal
set "INSTALLED_PYTHON=%LOCALAPPDATA%\Python\bin\python.exe"

pushd "%~dp0.."
if errorlevel 1 exit /b 1

if exist "%INSTALLED_PYTHON%" (
    "%INSTALLED_PYTHON%" -c "import sys; sys.exit(sys.version_info < (3, 10))" >nul 2>&1
    if not errorlevel 1 goto installed
)
py -3 -c "import sys; sys.exit(sys.version_info < (3, 10))" >nul 2>&1
if not errorlevel 1 goto launcher
python -c "import sys; sys.exit(sys.version_info < (3, 10))" >nul 2>&1
if not errorlevel 1 goto on_path
echo Python 3.10 or later is required. https://www.python.org/downloads/windows/
popd
exit /b 1

:installed
"%INSTALLED_PYTHON%" -B -m map_road_importer %*
goto result

:launcher
py -3 -B -m map_road_importer %*
goto result

:on_path
python -B -m map_road_importer %*

:result
set "IMPORT_STATUS=%ERRORLEVEL%"
popd
exit /b %IMPORT_STATUS%
