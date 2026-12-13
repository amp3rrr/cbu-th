<#
PC-side OTA uploader for cbu-th.

Hold the device button for 5 s first (LED: ticks, then fast flashing =
release). The PC's WiFi hops to the device AP (CBU-TH-OTA, open) for the
transfer; set -HomeSSID to have your network restored afterwards.
The device AP is open, so the Windows profile is added automatically.

Usage:
    powershell -ExecutionPolicy Bypass -File ota-upload.ps1 -Firmware .\firmware.uf2
#>
param(
    [string]$Firmware   = "$PSScriptRoot\firmware.uf2",
    [string]$DeviceSSID = 'CBU-TH-OTA',
    [string]$HomeSSID   = ''      # e.g. 'MyHomeWiFi' to auto-restore, '' = skip
)
$log = "$PSScriptRoot\ota_upload.log"
function L($m) { "$([DateTime]::Now.ToString('HH:mm:ss')) $m" | Out-File -FilePath $log -Append -Encoding utf8 }
Set-Content -Path $log -Value "" -NoNewline

if (-not (Test-Path $Firmware)) { L "firmware not found: $Firmware"; exit 1 }

# make sure the (open) device-AP profile exists on Windows
netsh wlan add profile filename="$PSScriptRoot\ota_ap_profile.xml" user=current | Out-Null

L "connecting to $DeviceSSID"
netsh wlan connect name="$DeviceSSID" | Out-Null
$ok = $false
foreach ($i in 1..30) {
    try {
        $r = Invoke-WebRequest -Uri 'http://192.168.4.1/' -TimeoutSec 2 -UseBasicParsing
        if ($r.StatusCode -eq 200) { $ok = $true; break }
    } catch { }
    Start-Sleep -Milliseconds 800
}
L "ap_reachable=$ok (attempt $i)"
if ($ok) {
    L 'uploading firmware...'
    $res = & curl.exe -s -S --max-time 180 -X POST --data-binary "@$Firmware" `
        -H "Content-Type: application/octet-stream" http://192.168.4.1/ota 2>&1
    L ("upload response: " + ($res -join ' '))
} else {
    L 'AP never became reachable - is the device in OTA mode (5 s hold)?'
}

if ($HomeSSID) {
    L "restoring wifi '$HomeSSID'"
    netsh wlan connect name="$HomeSSID" | Out-Null
    Start-Sleep -Seconds 4
    L ("wifi now: " + ((netsh wlan show interfaces | Select-String 'SSID') -join '; '))
}
L 'done'
