[CmdletBinding()]
param([switch]$CheckOnly)

$ErrorActionPreference = 'Stop'
$adb = Get-Command adb.exe -ErrorAction Stop

# Require exactly one USB ADB device and verify that it is the M8 platform.
$device = & $adb.Source -d shell getprop ro.product.device
if ($LASTEXITCODE -ne 0) {
    throw 'ADB could not reach a single USB device. Connect the M8 and enable USB debugging.'
}
$model = & $adb.Source -d shell getprop ro.product.model
if ($LASTEXITCODE -ne 0 -or "$device".Trim() -ne 'rk3128_box' -or "$model".Trim() -ne 'Projector') {
    throw 'The USB device did not identify as the tested M8. Shutdown was canceled.'
}

if ($CheckOnly) {
    Write-Output 'M8 detected. No shutdown command was sent.'
    return
}

& $adb.Source -d shell reboot -p
if ($LASTEXITCODE -ne 0) {
    throw 'ADB did not confirm delivery. Check the projector power state before retrying.'
}
Write-Output 'Shutdown command sent to the M8.'
