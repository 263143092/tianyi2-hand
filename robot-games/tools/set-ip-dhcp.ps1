# set-ip-dhcp.ps1 - revert Ethernet adapter back to DHCP
# (for connecting the Slamtec chassis / a router). Run as admin.
Start-Transcript -Path "C:\Users\TONY\Desktop\robot-games\tools\set-ip-dhcp.log" -Force
$ErrorActionPreference = "Stop"
try {
    $a = Get-NetAdapter | Where-Object { $_.InterfaceDescription -like "*Realtek PCIe GbE*" -and $_.Status -ne "Disabled" } | Select-Object -First 1
    if (-not $a) { Write-Host "ERROR: ethernet adapter not found"; exit 1 }
    Write-Host ("adapter: " + $a.Name + " / " + $a.InterfaceDescription)
    $a | Remove-NetIPAddress -AddressFamily IPv4 -Confirm:$false -ErrorAction SilentlyContinue
    $a | Remove-NetRoute -AddressFamily IPv4 -Confirm:$false -ErrorAction SilentlyContinue
    $a | Set-NetIPInterface -Dhcp Enabled
    Write-Host "OK: adapter back to DHCP"
} catch {
    Write-Host ("FAILED: " + $_.Exception.Message)
    exit 1
}
Stop-Transcript
