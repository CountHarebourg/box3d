@echo off
setlocal EnableExtensions EnableDelayedExpansion
title Box3D - CG / LDLT Experiment Runner

rem This file lives in Experiment\. The repository root is its parent.
rem Strip the trailing slash: a quoted path ending in backslash can escape
rem the closing quote in Windows command-line parsing (notably cmake -S).
for %%I in ("%~dp0.") do set "EXP=%%~fI"
echo Runner version: 2026-12-18-fix19
for %%I in ("%EXP%\..") do set "REPO=%%~fI"
set "BUILD=%EXP%\_build"
set "COMMON_FLAGS=-DCMAKE_BUILD_TYPE=Release -DBOX3D_VALIDATE=ON -DBOX3D_SANITIZE=OFF -DBOX3D_PROFILE=OFF -DBOX3D_DOUBLE_PRECISION=OFF -DBOX3D_DISABLE_SIMD=OFF -DBOX3D_EXPERIMENTAL_AXIAL_STACKS=OFF -DBOX3D_EXPERIMENTAL_SUPPORT_CHAINS=OFF -DBOX3D_EXPERIMENTAL_JOINT_ISLAND_CHAINS=OFF -DBOX3D_EXPERIMENTAL_STATIONARY_GYRO_CHAINS=OFF -DBUILD_SHARED_LIBS=OFF"
set "OUT=%EXP%\Box3DExperimentResults"
set "ZIP=%EXP%\Box3DExperimentResults.zip"
set "PACKLOG=%EXP%\Box3DExperimentPackaging.log"
set "LOG=%OUT%\run.log"
set "FAILED=0"
set "STAGE=Starting"
rem Set to 1 here to run the longer full differential suite on every launch.
if not defined BOX3D_FULL_SUITE set "BOX3D_FULL_SUITE=0"
if /i "%~1"=="--full" set "BOX3D_FULL_SUITE=1"
rem Remove any previous archive now so an interrupted run cannot leave a stale ZIP.
if exist "%ZIP%" del /f /q "%ZIP%"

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
  git -C "%REPO%" branch --show-current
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

echo [1/7] Prepare matched native reference...
set "STAGE=Prepare matched native reference"
rem The CG configuration builds the identical benchmark against production Box3D.
echo [2/7] Native reference will be built with CG configuration...

echo [3/7] Configure and build CG...
set "BACKEND_BUILD_FAILED=0"
set "STAGE=Configure CG"
cmake -S "%EXP%" -B "%BUILD%\cg" %COMMON_FLAGS% -DBOX3D_COMPILE_WARNING_AS_ERROR=ON -DBOX3D_EXPERIMENTAL_JOINT_BACKEND=CG >> "%LOG%" 2>&1
if errorlevel 1 (
  set "BACKEND_BUILD_FAILED=1"
  set "FAILED=1"
  echo ERROR during: Configure CG
  >> "%LOG%" echo ERROR: Configure CG failed.
) else (
  set "STAGE=Build CG"
  cmake --build "%BUILD%\cg" --config Release --parallel >> "%LOG%" 2>&1
  if errorlevel 1 (
    set "BACKEND_BUILD_FAILED=1"
    set "FAILED=1"
    echo ERROR during: Build CG
    >> "%LOG%" echo ERROR: Build CG failed.
  )
)

echo [4/7] Configure and build LDLT...
set "STAGE=Configure LDLT"
cmake -S "%EXP%" -B "%BUILD%\ldlt" %COMMON_FLAGS% -DBOX3D_COMPILE_WARNING_AS_ERROR=ON -DBOX3D_EXPERIMENTAL_JOINT_BACKEND=LDLT >> "%LOG%" 2>&1
if errorlevel 1 (
  set "BACKEND_BUILD_FAILED=1"
  set "FAILED=1"
  echo ERROR during: Configure LDLT
  >> "%LOG%" echo ERROR: Configure LDLT failed.
) else (
  set "STAGE=Build LDLT"
  cmake --build "%BUILD%\ldlt" --config Release --parallel >> "%LOG%" 2>&1
  if errorlevel 1 (
    set "BACKEND_BUILD_FAILED=1"
    set "FAILED=1"
    echo ERROR during: Build LDLT
    >> "%LOG%" echo ERROR: Build LDLT failed.
  )
)
if "!BACKEND_BUILD_FAILED!"=="1" (
  set "STAGE=Experimental backend builds"
  echo ERROR: One or more backend builds failed. Both build logs are retained; tests are skipped.
  goto :package
)

rem Multi-config Visual Studio generators place Release executables in bin\Release.
rem Do not recursively search: CMake's ZERO_CHECK target also contains stale
rem files with the same executable names and must never be launched.
set "NATIVE_EXE=%BUILD%\cg\bin\Release\experiment_ragdoll_stability_native.exe"
if not exist "!NATIVE_EXE!" set "NATIVE_EXE=%BUILD%\cg\bin\experiment_ragdoll_stability_native.exe"
if not exist "!NATIVE_EXE!" (
  set "STAGE=Locate matched native benchmark"
  goto :failed
)
>> "%LOG%" echo Native benchmark: !NATIVE_EXE!
set "CG_EXE=%BUILD%\cg\bin\Release\experiment_ragdoll_stability.exe"
if not exist "!CG_EXE!" set "CG_EXE=%BUILD%\cg\bin\experiment_ragdoll_stability.exe"
set "LDLT_EXE=%BUILD%\ldlt\bin\Release\experiment_ragdoll_stability.exe"
if not exist "!LDLT_EXE!" set "LDLT_EXE=%BUILD%\ldlt\bin\experiment_ragdoll_stability.exe"
set "CG_CHECK=%BUILD%\cg\bin\Release\experiment_linear_solver_checks.exe"
if not exist "!CG_CHECK!" set "CG_CHECK=%BUILD%\cg\bin\experiment_linear_solver_checks.exe"
if not exist "!CG_EXE!" (
  set "STAGE=Locate CG benchmark"
  echo ERROR: CG benchmark executable missing: !CG_EXE!
  goto :failed
)
if not exist "!LDLT_EXE!" (
  set "STAGE=Locate LDLT benchmark"
  echo ERROR: LDLT benchmark executable missing: !LDLT_EXE!
  goto :failed
)
if not exist "!CG_CHECK!" (
  set "STAGE=Locate CG numerical checks"
  echo ERROR: CG numerical check executable missing: !CG_CHECK!
  goto :failed
)
>> "%LOG%" echo CG benchmark: !CG_EXE!
>> "%LOG%" echo LDLT benchmark: !LDLT_EXE!
>> "%LOG%" echo Standalone CG and LDLT checks: !CG_CHECK!

echo [5/7] Run standalone tests for BOTH CG and LDLT...
set "STAGE=CG and LDLT linear solver checks"
"!CG_CHECK!" > "%OUT%\linear_solver_checks.txt" 2>&1
if errorlevel 1 (
  set "FAILED=1"
  >> "%LOG%" echo Standalone CG/LDLT numerical checks failed. See linear_solver_checks.txt.
  echo ERROR: Standalone CG/LDLT numerical checks failed. Ragdoll runs are skipped.
  goto :package
)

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
set "STAGE=Verify benchmark backend identities"
python -c "import json,sys; d=json.load(open(sys.argv[1])); assert d.get('backend')==sys.argv[2], 'wrong backend: '+str(d.get('backend')); assert d.get('solver_solved_islands',0)>0, 'adapter solved no islands'; assert d.get('solver_fallback_islands',0)==0, 'unexpected chain fallback'; assert d.get('solver_max_relative_residual',1)<=2e-4, 'residual exceeds acceptance limit'" "%OUT%\cg_spherical_chain.json" CG >> "%LOG%" 2>&1
if errorlevel 1 goto :failed
python -c "import json,sys; d=json.load(open(sys.argv[1])); assert d.get('backend')==sys.argv[2], 'wrong backend: '+str(d.get('backend')); assert d.get('solver_solved_islands',0)>0, 'adapter solved no islands'; assert d.get('solver_fallback_islands',0)==0, 'unexpected chain fallback'; assert d.get('solver_max_relative_residual',1)<=2e-4, 'residual exceeds acceptance limit'" "%OUT%\ldlt_spherical_chain.json" LDLT >> "%LOG%" 2>&1
if errorlevel 1 goto :failed
python -c "import json,sys; d=json.load(open(sys.argv[1])); assert d.get('backend')=='CG', 'wrong backend'; assert d.get('solver_solved_islands',0)>0, 'adapter solved no islands'; assert d.get('solver_fallback_islands',0)==0, 'unexpected chain fallback'; assert d.get('solver_max_relative_residual',1)<=2e-4, 'residual exceeds acceptance limit'" "%OUT%\cg_revolute_chain.json" >> "%LOG%" 2>&1
if errorlevel 1 goto :failed
python -c "import json,sys; d=json.load(open(sys.argv[1])); assert d.get('backend')=='LDLT', 'wrong backend'; assert d.get('solver_solved_islands',0)>0, 'adapter solved no islands'; assert d.get('solver_fallback_islands',0)==0, 'unexpected chain fallback'; assert d.get('solver_max_relative_residual',1)<=2e-4, 'residual exceeds acceptance limit'" "%OUT%\ldlt_revolute_chain.json" >> "%LOG%" 2>&1
if errorlevel 1 goto :failed
set "STAGE=native spherical_tree"
"!NATIVE_EXE!" 4 100 1 1 360 18 > "%OUT%\native_spherical_tree.json" 2>> "%LOG%"
if errorlevel 1 goto :failed
set "STAGE=cg spherical_tree"
"!CG_EXE!" 4 100 1 1 360 18 > "%OUT%\cg_spherical_tree.json" 2>> "%LOG%"
if errorlevel 1 goto :failed
python -c "import json,sys; d=json.load(open(sys.argv[1])); assert d.get('backend')==sys.argv[2]; assert d.get('solver_solved_islands',0)>0; assert d.get('solver_fallback_islands',0)==0; assert d.get('solver_max_relative_residual',1)<=2e-4" "%OUT%\cg_spherical_tree.json" CG >> "%LOG%" 2>&1
if errorlevel 1 goto :failed
set "STAGE=ldlt spherical_tree"
"!LDLT_EXE!" 4 100 1 1 360 18 > "%OUT%\ldlt_spherical_tree.json" 2>> "%LOG%"
if errorlevel 1 goto :failed
python -c "import json,sys; d=json.load(open(sys.argv[1])); assert d.get('backend')==sys.argv[2]; assert d.get('solver_solved_islands',0)>0; assert d.get('solver_fallback_islands',0)==0; assert d.get('solver_max_relative_residual',1)<=2e-4" "%OUT%\ldlt_spherical_tree.json" LDLT >> "%LOG%" 2>&1
if errorlevel 1 goto :failed
set "STAGE=native revolute_tree"
"!NATIVE_EXE!" 5 100 1 1 360 18 > "%OUT%\native_revolute_tree.json" 2>> "%LOG%"
if errorlevel 1 goto :failed
set "STAGE=cg revolute_tree"
"!CG_EXE!" 5 100 1 1 360 18 > "%OUT%\cg_revolute_tree.json" 2>> "%LOG%"
if errorlevel 1 goto :failed
python -c "import json,sys; d=json.load(open(sys.argv[1])); assert d.get('backend')==sys.argv[2]; assert d.get('solver_solved_islands',0)>0; assert d.get('solver_fallback_islands',0)==0; assert d.get('solver_max_relative_residual',1)<=2e-4" "%OUT%\cg_revolute_tree.json" CG >> "%LOG%" 2>&1
if errorlevel 1 goto :failed
set "STAGE=ldlt revolute_tree"
"!LDLT_EXE!" 5 100 1 1 360 18 > "%OUT%\ldlt_revolute_tree.json" 2>> "%LOG%"
if errorlevel 1 goto :failed
python -c "import json,sys; d=json.load(open(sys.argv[1])); assert d.get('backend')==sys.argv[2]; assert d.get('solver_solved_islands',0)>0; assert d.get('solver_fallback_islands',0)==0; assert d.get('solver_max_relative_residual',1)<=2e-4" "%OUT%\ldlt_revolute_tree.json" LDLT >> "%LOG%" 2>&1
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
set "STAGE=Verify humanoid native fallback"
python -c "import json,sys; d=json.load(open(sys.argv[1])); assert d.get('solver_attempted_islands',0)>0; assert d.get('solver_fallback_islands',0)>0" "%OUT%\cg_humanoid_impact.json" >> "%LOG%" 2>&1
if errorlevel 1 goto :failed
python -c "import json,sys; d=json.load(open(sys.argv[1])); assert d.get('solver_attempted_islands',0)>0; assert d.get('solver_fallback_islands',0)>0" "%OUT%\ldlt_humanoid_impact.json" >> "%LOG%" 2>&1
if errorlevel 1 goto :failed

if "%BOX3D_FULL_SUITE%"=="1" (
  echo [7/7] Running full paired suite. This can take a while...
  set "STAGE=Full CG versus native comparison"
  python "%EXP%\compare_ragdoll_stability.py" "!NATIVE_EXE!" "!CG_EXE!" --expect-backend CG --repeats 6 --output "%OUT%\comparison_cg.json" >> "%OUT%\comparison_cg.txt" 2>&1
  if errorlevel 1 (
    set "FAILED=1"
    >> "%LOG%" echo WARNING: CG full comparison reported regressions. See comparison_cg.txt and comparison_cg.json.
  )
  set "STAGE=Full LDLT versus native comparison"
  python "%EXP%\compare_ragdoll_stability.py" "!NATIVE_EXE!" "!LDLT_EXE!" --expect-backend LDLT --repeats 6 --output "%OUT%\comparison_ldlt.json" >> "%OUT%\comparison_ldlt.txt" 2>&1
  if errorlevel 1 (
    set "FAILED=1"
    >> "%LOG%" echo WARNING: LDLT full comparison reported regressions. See comparison_ldlt.txt and comparison_ldlt.json.
  )
) else (
  >> "%LOG%" echo Full differential suite skipped for fast default run. Run with --full or set BOX3D_FULL_SUITE=1 to enable it.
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
if exist "%ZIP%.tmp.zip" del /f /q "%ZIP%.tmp.zip"
if exist "%PACKLOG%" del /f /q "%PACKLOG%"
python "%EXP%\package_results.py" "%OUT%" "%ZIP%" > "%PACKLOG%" 2>&1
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
echo Fast mode runs matched chain and branching tree smoke tests; full differential timing is opt-in with --full.
echo.
pause
exit /b %FAILED%
