$ErrorActionPreference = "Stop"

Set-Location -LiteralPath $PSScriptRoot

Write-Host "========================================" -ForegroundColor Cyan
Write-Host "SAILWINT ADVANCED MPC - SIMULATION ONLY" -ForegroundColor Cyan
Write-Host "========================================" -ForegroundColor Cyan

python -u .\advanced_mavlink_interface.py --run
