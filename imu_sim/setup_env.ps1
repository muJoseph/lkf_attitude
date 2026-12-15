# Creates .venv next to this script and installs requirements.txt.
# Usage:  powershell -ExecutionPolicy Bypass -File .\setup_env.ps1
$ErrorActionPreference = "Stop"
Set-Location $PSScriptRoot

if (-not (Test-Path ".venv\Scripts\python.exe")) {
    Write-Host "Creating virtual environment in .venv ..."
    python -m venv .venv
}
.\.venv\Scripts\python -m pip install --upgrade pip
.\.venv\Scripts\python -m pip install -r requirements.txt   # needs git on PATH for gnss-ins-sim

Write-Host "`nRunning self-test ..."
.\.venv\Scripts\python -m imu_sim selftest
