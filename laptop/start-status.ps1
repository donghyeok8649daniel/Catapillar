param(
    [string]$Pi = "richard1of2@100.101.6.119",
    [string]$Python = "python",
    [string]$RollWeights,
    [double]$CropHz = 4,
    [Nullable[double]]$NotchHz,
    [string]$MotionCalibration,
    [string]$StereoCalibration,
    [ValidateSet("A","B")][string]$CalibrationLeft,
    [string]$CropLog
)
$ErrorActionPreference = "Stop"
Write-Host "Connecting to $Pi over Tailscale. Dashboard: http://127.0.0.1:8765"
if (!$RollWeights) {
    $model = Join-Path $PSScriptRoot "..\yolo11n.pt"
    if (!(Test-Path $model)) { $model = Join-Path $PSScriptRoot "..\..\Catapillar\yolo11n.pt" }
    if (Test-Path $model) { $RollWeights = $model }
}
$options = @("--ssh", $Pi)
$options += @("--crop-hz", $CropHz.ToString([cultureinfo]::InvariantCulture))
if ($null -ne $NotchHz) { $options += @("--notch-hz", $NotchHz.ToString([cultureinfo]::InvariantCulture)) }
if ($MotionCalibration) { $options += @("--motion-calibration", (Resolve-Path $MotionCalibration).Path) }
if ($RollWeights) { $options += @("--roll-weights", (Resolve-Path $RollWeights).Path) }
if ($StereoCalibration -or $CalibrationLeft -or $CropLog) {
    if (!$StereoCalibration -or !$CalibrationLeft -or !$CropLog) { throw "Specify StereoCalibration, CalibrationLeft and CropLog together." }
    $options += @("--stereo-calibration", $ExecutionContext.SessionState.Path.GetUnresolvedProviderPathFromPSPath($StereoCalibration),
                  "--calibration-left", $CalibrationLeft, "--crop-log", $ExecutionContext.SessionState.Path.GetUnresolvedProviderPathFromPSPath($CropLog))
}
Push-Location (Join-Path $PSScriptRoot "..")
try { & $Python -m laptop.status_ui @options; $result = $LASTEXITCODE }
finally { Pop-Location }
exit $result
