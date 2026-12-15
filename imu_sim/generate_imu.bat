@echo off
setlocal EnableExtensions EnableDelayedExpansion

rem Double-click / run from anywhere: always work from this folder
cd /d "%~dp0"

title IMU Sim Generator
echo.
echo  LSM6DSOX IMU scenario generator
echo  ================================
echo.

if not exist ".venv\Scripts\python.exe" (
    echo  ERROR: venv not found at .venv\Scripts\python.exe
    echo  Run setup_env.ps1 first, then try again.
    echo.
    pause
    exit /b 1
)

if not exist "scenarios\*.json" (
    echo  ERROR: no scenario JSON files in scenarios\
    echo.
    pause
    exit /b 1
)

rem Curated menu order + one-line blurbs. Unknown scenarios\*.json still appear after.
call :add_preset "hover_clean"        "baseline hover, sensor noise only"
call :add_preset "hover_gusts"        "jitter + tilts + lateral/vertical gusts"
call :add_preset "hover_gusts_ortho"  "hover_gusts, then delayed +/-x +/-y +/-z gusts"
call :add_preset "hover_rpy_steps"    "roll +/- , pitch +/- , yaw CCW/CW, then hover"
call :add_preset "hover_mission"      "RPY steps, then orthogonal gusts, then settle"
call :add_preset "hover_stress"       "hard filter stress (tilted start, vib tone)"
call :add_preset "orientation_check"  "noiseless sign/orientation check for QSPICE"

rem Append any other scenarios\*.json not already listed
for %%F in (scenarios\*.json) do (
    set "FOUND=0"
    for /L %%I in (1,1,!COUNT!) do (
        if /I "!PRESET[%%I]!"=="%%~nF" set "FOUND=1"
    )
    if "!FOUND!"=="0" call :add_preset "%%~nF" "custom scenario"
)

if "!COUNT!"=="0" (
    echo  ERROR: no presets found
    echo.
    pause
    exit /b 1
)

echo.
set /p "CHOICE=Select preset [1-!COUNT!]: "
if not defined CHOICE (
    echo  Cancelled.
    pause
    exit /b 1
)

set "NAME="
for /L %%I in (1,1,!COUNT!) do (
    if "!CHOICE!"=="%%I" set "NAME=!PRESET[%%I]!"
)
if not defined NAME (
    echo  Invalid selection: !CHOICE!
    echo.
    pause
    exit /b 1
)

if not exist "scenarios\!NAME!.json" (
    echo  ERROR: scenarios\!NAME!.json not found
    echo.
    pause
    exit /b 1
)

echo.
set /p "DO_VIEW=Open viewer after generate? [y/N]: "
set /p "DO_PWL=Also export QSPICE PWL files? [y/N]: "
echo.

set "EXTRA="
if /I "!DO_VIEW!"=="y" set "EXTRA=!EXTRA! --view"
if /I "!DO_PWL!"=="y"  set "EXTRA=!EXTRA! --pwl"

echo  Running: .venv\Scripts\python -m imu_sim generate !NAME!!EXTRA!
echo.
".venv\Scripts\python.exe" -m imu_sim generate !NAME!!EXTRA!
set "ERR=!ERRORLEVEL!"

echo.
if not "!ERR!"=="0" (
    echo  Generate failed with exit code !ERR!
) else (
    echo  Done. Output under output\!NAME!\
)
echo.
pause
exit /b !ERR!

rem ---- helpers ---------------------------------------------------------------
:add_preset
if not defined COUNT set "COUNT=0"
if not exist "scenarios\%~1.json" goto :eof
set /a COUNT+=1
set "PRESET[!COUNT!]=%~1"
echo   !COUNT!. %~1
echo       %~2
goto :eof
