param(
    [string]$Pi = "richard1of2@100.101.6.119",
    [string]$Python = "python"
)
$ErrorActionPreference = "Stop"
Write-Host "Connecting to $Pi over Tailscale. Dashboard: http://127.0.0.1:8765"
& $Python (Join-Path $PSScriptRoot "status_ui.py") --ssh $Pi
exit $LASTEXITCODE
