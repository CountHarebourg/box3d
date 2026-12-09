@echo off
setlocal
pushd "%~dp0" || exit /b 1
set "BOX3D_RUN_EXIT_CODE=1"

rem Prefer the Windows Python launcher, but support a normal Python installation.
py -3 -c "import sys; sys.exit(sys.version_info < (3, 8))" >nul 2>&1
if errorlevel 1 goto try_python
py -3 -u "benchmark\run_axial_windows.py"
set "BOX3D_RUN_EXIT_CODE=%ERRORLEVEL%"
goto done

:try_python
python -c "import sys; sys.exit(sys.version_info < (3, 8))" >nul 2>&1
if errorlevel 1 goto no_python
python -u "benchmark\run_axial_windows.py"
set "BOX3D_RUN_EXIT_CODE=%ERRORLEVEL%"
goto done

:no_python
echo ERROR: Python 3.8 or newer is required. Install Python or add it to PATH.

:done
popd
if /i not "%~1"=="--no-pause" pause
exit /b %BOX3D_RUN_EXIT_CODE%
