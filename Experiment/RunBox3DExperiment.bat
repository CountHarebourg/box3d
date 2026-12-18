@echo off
setlocal EnableExtensions EnableDelayedExpansion
title Box3D - CG / LDLT Experiment Runner

rem This file lives in Experiment\. The repository root is its parent.
rem Strip the trailing slash: a quoted path ending in backslash can escape
rem the closing quote in Windows command-line parsing (notably cmake -S).
for %%I in ("%~dp0.") do set "EXP=%%~fI"
echo Runner version: 2026-12-18-fix3
for %%I in ("%EXP%\..") do set "REPO=%%~fI"
set "BUILD=%EXP%\_build"
set "OUT=%EXP%\Box3DExperimentResults"
set "ZIP=%EXP%\Box3DExperimentResults.zip"
set "PACKLOG=%EXP%\Box3DExperimentPackaging.log"
set "LOG=%OUT%\run.log"
set "FAILED=0"
set "STAGE=Starting"
rem Set to 1 here to run the longer full differential suite on every launch.
set "BOX3D_FULL_SUITE=0"

echo.
echo ============================================================
echo   Box3D CG / LDLT experiment runner
echo ============================================================
echo.
echo Results ZIP will be overwritten:
echo   "%ZIP%"
echo.

if exist "%OUT%" rmdir /s /q "%OUT%"
mkdir "%OUT%" 2>nul
if not exist "%OUT%" (
  echo ERROR: Cannot create results folder.
  exit /b 1
)
> "%LOG%" echo Box3D experiment run started: %DATE% %TIME%
>> "%LOG%" echo Repository: %REPO%
>> "%LOG%" echo Experiment folder: %EXP%

rem Capture machine and toolchain details for reproducibility.
powershell -NoProfile -ExecutionPolicy Bypass -Command ^
 "$os=Get-CimInstance Win32_OperatingSystem; $cpu=Get-CimInstance Win32_Processor | Select-Object -First 1; [ordered]@{Computer=$env:COMPUTERNAME;OS=$os.Caption;OSVersion=$os.Version;CPU=$cpu.Name;LogicalProcessors=$env:NUMBER_OF_PROCESSORS;Date=(Get-Date).ToString('o')} | ConvertTo-Json | Set-Content -Encoding UTF8 '%OUT%\machine.json'" >> "%LOG%" 2>&1

where cmake >nul 2>&1
if errorlevel 1 (
  set "STAGE=Checking prerequisites"
  echo ERROR: CMake was not found in PATH. Install CMake and reopen this window.
  set "FAILED=1"
  >> "%LOG%" echo ERROR: cmake not found
  goto :package
)
where python >nul 2>&1
if errorlevel 1 (
  echo ERROR: Python was not found in PATH. Install Python 3 and enable Add to PATH.
  set "FAILED=1"
  >> "%LOG%" echo ERROR: python not found
  goto :package
)

set "STAGE=Recording tool versions"
(
  echo === CMake ===
  cmake --version
  echo.
  echo === Python ===
  python --version
  echo.
  echo === Git ===
  git -C "%REPO%" rev-parse --show-toplevel
  git -C "%REPO%" rev-parse HEAD
  git -C "%REPO%" status --short
) >> "%LOG%" 2>&1

if not exist "%REPO%\CMakeLists.txt" (
  echo ERROR: Repository root not found. Keep this BAT inside the repository's Experiment folder.
  set "FAILED=1"
  >> "%LOG%" echo ERROR: root CMakeLists.txt missing
  goto :package
)

if not exist "%BUILD%" mkdir "%BUILD%"

echo [1/7] Configure native baseline...
set "STAGE=Configure native baseline"
cmake -S "%REPO%" -B "%BUILD%\native" -DCMAKE_BUILD_TYPE=Release -DBOX3D_BENCHMARKS=ON -DBOX3D_SAMPLES=OFF -DBOX3D_UNIT_TESTS=OFF -DBOX3D_DOCS=OFF >> "%LOG%" 2>&1
if errorlevel 1 goto :failed
echo [2/7] Build native baseline...
set "STAGE=Build native baseline"
cmake --build "%BUILD%\native" --config Release --target ragdoll_stability --parallel >> "%LOG%" 2>&1
if errorlevel 1 goto :failed

set "NATIVE_EXE=%BUILD%\native\bin\Release\ragdoll_stability.exe"
if not exist "!NATIVE_EXE!" set "NATIVE_EXE="
if not defined NATIVE_EXE (
  for /r "%BUILD%\native" %%F in (ragdoll_stability.exe) do if not defined NATIVE_EXE set "NATIVE_EXE=%%F"
)
if not defined NATIVE_EXE (
  for /r "%BUILD%\native" %%F in (ragdoll_stability) do if not defined NATIVE_EXE set "NATIVE_EXE=%%F"
)
if not defined NATIVE_EXE (
  set "STAGE=Locate native benchmark executable"
  echo ERROR: Could not locate ragdoll_stability executable.
  goto :failed
)
>> "%LOG%" echo Native benchmark: !NATIVE_EXE!

echo [3/7] Configure and build CG...
set "STAGE=Configure CG"
cmake -S "%EXP%" -B "%BUILD%\cg" -DCMAKE_BUILD_TYPE=Release -DBOX3D_COMPILE_WARNING_AS_ERROR=ON -DBOX3D_EXPERIMENTAL_JOINT_BACKEND=CG >> "%LOG%" 2>&1
if errorlevel 1 goto :failed
set "STAGE=Build CG"
cmake --build "%BUILD%\cg" --config Release --parallel >> "%LOG%" 2>&1
if errorlevel 1 goto :failed

echo [4/7] Configure and build LDLT...
set "STAGE=Configure LDLT"
cmake -S "%EXP%" -B "%BUILD%\ldlt" -DCMAKE_BUILD_TYPE=Release -DBOX3D_COMPILE_WARNING_AS_ERROR=ON -DBOX3D_EXPERIMENTAL_JOINT_BACKEND=LDLT >> "%LOG%" 2>&1
if errorlevel 1 goto :failed
set "STAGE=Build LDLT"
cmake --build "%BUILD%\ldlt" --config Release --parallel >> "%LOG%" 2>&1
if errorlevel 1 goto :failed

set "CG_EXE="
set "LDLT_EXE="
set "CG_CHECK="
set "LDLT_CHECK="
for /r "%BUILD%\cg" %%F in (experiment_ragdoll_stability.exe) do set "CG_EXE=%%F"
for /r "%BUILD%\ldlt" %%F in (experiment_ragdoll_stability.exe) do set "LDLT_EXE=%%F"
for /r "%BUILD%\cg" %%F in (experiment_linear_solver_checks.exe) do set "CG_CHECK=%%F"
for /r "%BUILD%\ldlt" %%F in (experiment_linear_solver_checks.exe) do set "LDLT_CHECK=%%F"
if not defined CG_EXE (
  set "STAGE=Locate CG benchmark"
  echo ERROR: CG benchmark executable missing.
  goto :failed
)
if not defined LDLT_EXE (
  set "STAGE=Locate LDLT benchmark"
  echo ERROR: LDLT benchmark executable missing.
  goto :failed
)
if not defined CG_CHECK (
  set "STAGE=Locate CG numerical checks"
  echo ERROR: CG numerical check executable missing.
  goto :failed
)
if not defined LDLT_CHECK (
  set "STAGE=Locate LDLT numerical checks"
  echo ERROR: LDLT numerical check executable missing.
  goto :failed
)
>> "%LOG%" echo CG benchmark: !CG_EXE!
>> "%LOG%" echo LDLT benchmark: !LDLT_EXE!

echo [5/7] Run numerical solver checks...
set "STAGE=CG numerical checks"
"!CG_CHECK!" > "%OUT%\cg_linear_checks.txt" 2>&1
if errorlevel 1 goto :failed
set "STAGE=LDLT numerical checks"
"!LDLT_CHECK!" > "%OUT%\ldlt_linear_checks.txt" 2>&1
if errorlevel 1 goto :failed

echo [6/7] Run native, CG and LDLT ragdoll smoke tests...
set "STAGE=Native spherical chain"
"!NATIVE_EXE!" 0 100 1 1 360 18 > "%OUT%\native_spherical_chain.json" 2>> "%LOG%"
if errorlevel 1 goto :failed
set "STAGE=Native revolute chain"
"!NATIVE_EXE!" 1 100 1 1 360 18 > "%OUT%\native_revolute_chain.json" 2>> "%LOG%"
if errorlevel 1 goto :failed
set "STAGE=CG spherical chain"
"!CG_EXE!" 0 100 1 1 360 18 > "%OUT%\cg_spherical_chain.json" 2>> "%LOG%"
if errorlevel 1 goto :failed
set "STAGE=CG revolute chain"
"!CG_EXE!" 1 100 1 1 360 18 > "%OUT%\cg_revolute_chain.json" 2>> "%LOG%"
if errorlevel 1 goto :failed
set "STAGE=LDLT spherical chain"
"!LDLT_EXE!" 0 100 1 1 360 18 > "%OUT%\ldlt_spherical_chain.json" 2>> "%LOG%"
if errorlevel 1 goto :failed
set "STAGE=LDLT revolute chain"
"!LDLT_EXE!" 1 100 1 1 360 18 > "%OUT%\ldlt_revolute_chain.json" 2>> "%LOG%"
if errorlevel 1 goto :failed
set "STAGE=Native humanoid impact baseline"
"!NATIVE_EXE!" 2 0 1 1 360 18 > "%OUT%\native_humanoid_impact.json" 2>> "%LOG%"
if errorlevel 1 goto :failed
set "STAGE=CG humanoid impact fallback"
"!CG_EXE!" 2 0 1 1 360 18 > "%OUT%\cg_humanoid_impact.json" 2>> "%LOG%"
if errorlevel 1 goto :failed
set "STAGE=LDLT humanoid impact fallback"
"!LDLT_EXE!" 2 0 1 1 360 18 > "%OUT%\ldlt_humanoid_impact.json" 2>> "%LOG%"
if errorlevel 1 goto :failed

if "%BOX3D_FULL_SUITE%"=="1" (
  echo [7/7] Running full paired suite. This can take a while...
  set "STAGE=Full CG versus native comparison"
  python "%EXP%compare_ragdoll_stability.py" "!NATIVE_EXE!" "!CG_EXE!" --repeats 6 --output "%OUT%\comparison_cg.json" >> "%OUT%\comparison_cg.txt" 2>&1
  if errorlevel 1 (
    set "FAILED=1"
    >> "%LOG%" echo WARNING: CG full comparison reported regressions. See comparison_cg.txt and comparison_cg.json.
  )
  set "STAGE=Full LDLT versus native comparison"
  python "%EXP%compare_ragdoll_stability.py" "!NATIVE_EXE!" "!LDLT_EXE!" --repeats 6 --output "%OUT%\comparison_ldlt.json" >> "%OUT%\comparison_ldlt.txt" 2>&1
  if errorlevel 1 (
    set "FAILED=1"
    >> "%LOG%" echo WARNING: LDLT full comparison reported regressions. See comparison_ldlt.txt and comparison_ldlt.json.
  )
) else (
  >> "%LOG%" echo Full differential suite skipped for fast default run. Set BOX3D_FULL_SUITE=1 in the BAT to enable it.
)

goto :package

:failed
set "FAILED=1"
>> "%LOG%" echo.
>> "%LOG%" echo FAILED STAGE: !STAGE!
echo.
echo ERROR during: !STAGE!
echo The diagnostic ZIP will still be created.

:package
>> "%LOG%" echo.
>> "%LOG%" echo Final status: FAILED=!FAILED!
>> "%LOG%" echo Last stage: !STAGE!
>> "%LOG%" echo Finished: %DATE% %TIME%

rem Always replace the one ZIP beside this BAT. Never include build directories.
rem Package logging is kept OUTSIDE the source folder so the ZIP tool never
rem tries to read a log file that CMD currently has open for redirection.
if exist "%ZIP%" del /f /q "%ZIP%"
if exist "%ZIP%.tmp" del /f /q "%ZIP%.tmp"
if exist "%PACKLOG%" del /f /q "%PACKLOG%"
powershell -NoProfile -ExecutionPolicy Bypass -Command ^
 "$ErrorActionPreference='Stop'; $src='%OUT%'; $dst='%ZIP%'; $tmp=[IO.Path]::ChangeExtension($dst,'tmp.zip'); try { Add-Type -AssemblyName System.IO.Compression.FileSystem; if (Test-Path -LiteralPath $tmp) { Remove-Item -LiteralPath $tmp -Force }; [IO.Compression.ZipFile]::CreateFromDirectory($src,$tmp,[IO.Compression.CompressionLevel]::Optimal,$false); if (!(Test-Path -LiteralPath $tmp)) { throw 'Temporary ZIP was not created' }; $tmpInfo=Get-Item -LiteralPath $tmp; if ($tmpInfo.Length -le 0) { throw 'Temporary ZIP is empty' }; if (Test-Path -LiteralPath $dst) { Remove-Item -LiteralPath $dst -Force }; Move-Item -LiteralPath $tmp -Destination $dst -Force; if (!(Test-Path -LiteralPath $dst)) { throw 'Final ZIP is missing' }; $finalInfo=Get-Item -LiteralPath $dst; if ($finalInfo.Length -le 0) { throw 'Final ZIP is empty' }; Write-Output ('ZIP_CREATED=' + $dst); Write-Output ('ZIP_BYTES=' + (Get-Item -LiteralPath $dst).Length) } catch { Write-Error $_; exit 1 }" > "%PACKLOG%" 2>&1
if errorlevel 1 (
  echo ERROR: Could not create results ZIP. Packaging details:
  type "%PACKLOG%"
  >> "%LOG%" echo ZIP packaging failed. See adjacent Box3DExperimentPackaging.log.
  pause
  exit /b 2
)
type "%PACKLOG%"
>> "%LOG%" echo ZIP packaging succeeded: "%ZIP%"

echo.
echo ============================================================
if "%FAILED%"=="0" (
  echo   RUN FINISHED - no harness/build/acceptance failures
) else (
  echo   RUN FINISHED - failures recorded; send the ZIP anyway
)
echo.
echo   ZIP: "%ZIP%"
for %%F in ("%ZIP%") do echo   Size: %%~zF bytes
echo ============================================================
echo.
echo Please send Box3DExperimentResults.zip back in ChatGPT.
echo Build cache is retained under Experiment\_build for faster reruns.
echo Fast mode runs focused paired chain tests; full suite is opt-in in this BAT.
echo.
pause
exit /b %FAILED%
