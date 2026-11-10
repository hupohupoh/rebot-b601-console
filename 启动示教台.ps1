param([switch]$NoBrowser)
$ErrorActionPreference = 'Stop'
$consoleUrl = 'http://127.0.0.1:18765'
& ssh -o BatchMode=yes -o ConnectTimeout=10 jetson 'python3 /home/isaac/rebot_console/scripts/manage_service.py start'
if ($LASTEXITCODE -ne 0) { throw 'Nano service did not start. Check SSH and the Nano server log.' }
$consoleReady = $false
try { $consoleReady = (Invoke-RestMethod "$consoleUrl/api/status" -TimeoutSec 2).ok -eq $true } catch {}
if (-not $consoleReady) {
    $runtimeDir = Join-Path $PSScriptRoot '.runtime'
    New-Item -ItemType Directory -Path $runtimeDir -Force | Out-Null
    $tunnelProcess = Start-Process -FilePath 'ssh.exe' -ArgumentList @('-N','-o','BatchMode=yes','-o','ExitOnForwardFailure=yes','-o','ServerAliveInterval=20','-L','127.0.0.1:18765:127.0.0.1:8765','jetson') -WindowStyle Hidden -PassThru -RedirectStandardError (Join-Path $runtimeDir 'tunnel.log')
    for ($attempt = 0; $attempt -lt 30; $attempt++) {
        try { $consoleReady = (Invoke-RestMethod "$consoleUrl/api/status" -TimeoutSec 1).ok -eq $true } catch {}
        if ($consoleReady) { break }
        if ($tunnelProcess.HasExited) { throw 'SSH tunnel failed. Check .runtime/tunnel.log.' }
        Start-Sleep -Milliseconds 200
    }
    if (-not $consoleReady) { throw 'Console not reachable. Check the Ethernet cable and SSH tunnel.' }
    $tunnelProcess.Id | Set-Content (Join-Path $runtimeDir 'tunnel.pid')
}
Write-Output "reBot console: $consoleUrl"
if (-not $NoBrowser) { Start-Process $consoleUrl }
