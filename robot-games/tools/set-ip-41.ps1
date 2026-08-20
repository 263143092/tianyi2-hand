# set-ip-41.ps1 - set Ethernet adapter to static 192.168.41.100/24
# (for the robot main-controller debug network). Run as admin.
# Revert with set-ip-dhcp.ps1
Start-Transcript -Path "C:\Users\TONY\Desktop\robot-games\tools\set-ip-41.log" -Force
$ErrorActionPreference = "Stop"
try {
    $a = Get-NetAdapter | Where-Object { $_.InterfaceDescription -like "*Realtek PCIe GbE*" -and $_.Status -ne "Disabled" } | Select-Object -First 1
    if (-not $a) { Write-Host "ERROR: ethernet adapter not found"; exit 1 }
    Write-Host ("adapter: " + $a.Name + " / " + $a.InterfaceDescription)
    $a | Set-NetIPInterface -Dhcp Disabled
    $a | Remove-NetIPAddress -AddressFamily IPv4 -Confirm:$false -ErrorAction SilentlyContinue
    $a | Remove-NetRoute -AddressFamily IPv4 -Confirm:$false -ErrorAction SilentlyContinue
    $a | New-NetIPAddress -AddressFamily IPv4 -IPAddress 192.168.41.100 -PrefixLength 24 | Out-Null
    Write-Host "OK: static 192.168.41.100/24 set (no gateway; internet stays on WLAN)"
} catch {
    Write-Host ("FAILED: " + $_.Exception.Message)
    exit 1
}
Stop-Transcript
