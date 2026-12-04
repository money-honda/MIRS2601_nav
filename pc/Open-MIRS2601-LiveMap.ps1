param([switch]$EnsureStarted)
$ErrorActionPreference = 'Stop'
$ProgressPreference = 'SilentlyContinue'
. (Join-Path $PSScriptRoot 'LiveMapHealth.ps1')
$mapRuntime = 'C:/Users/money/.cache/codex-runtimes/codex-primary-runtime/dependencies/python/python.exe'
$mapSsh = Join-Path $env:WINDIR 'System32/OpenSSH/ssh.exe'
$remoteRecovery = 'cd /home/mirs2601/mirs260x_migration && bash tools/mirs-command.sh prepare-view'
$remoteSession = 'cd /home/mirs2601/mirs260x_migration && bash tools/mirs-command.sh view-session'

function Test-MapEndpoint([string]$Url) {
    try { return (Invoke-WebRequest -UseBasicParsing -Uri $Url -TimeoutSec 2).StatusCode -eq 200 }
    catch { return $false }
}

function Start-MapHelper([string]$Script, [switch]$Restart) {
    $scriptPath = Join-Path $PSScriptRoot $Script
    $helpers = @(Get-CimInstance Win32_Process -Filter "Name = 'python.exe'" | Where-Object {
        $_.CommandLine -and $_.CommandLine.Contains($scriptPath)
    })
    if ($Restart) {
        foreach ($helper in $helpers) { Stop-Process -Id $helper.ProcessId -ErrorAction Stop }
        $helpers = @()
    }
    if ($helpers.Count -eq 0) {
        $previous = $env:MIRS_DISABLE_WSL_RECOVERY
        try {
            $env:MIRS_DISABLE_WSL_RECOVERY = '1'
            Start-Process -FilePath $mapRuntime -ArgumentList @(('"' + $scriptPath + '"')) `
                -WorkingDirectory $PSScriptRoot -WindowStyle Hidden `
                -RedirectStandardOutput (Join-Path $PSScriptRoot ($Script + '.log')) `
                -RedirectStandardError (Join-Path $PSScriptRoot ($Script + '.err'))
        } finally {
            if ($null -eq $previous) { Remove-Item Env:MIRS_DISABLE_WSL_RECOVERY -ErrorAction SilentlyContinue }
            else { $env:MIRS_DISABLE_WSL_RECOVERY = $previous }
        }
    }
}

function Stop-StaleMapForward {
    $ports = @(Get-NetTCPConnection -State Listen -LocalPort 8767,8768 -ErrorAction SilentlyContinue)
    foreach ($owner in @($ports.OwningProcess | Sort-Object -Unique)) {
        if (-not $owner) { continue }
        $process = Get-CimInstance Win32_Process -Filter "ProcessId = $owner"
        if (-not (Test-MirsForwardOwner $process)) {
            throw '表示用ポートを別の処理が使用しています。その処理は自動停止しません。'
        }
        Stop-Process -Id $owner -ErrorAction Stop
    }
    $until = [DateTime]::UtcNow.AddSeconds(4)
    do {
        $remaining = @(Get-NetTCPConnection -State Listen -LocalPort 8767,8768 -ErrorAction SilentlyContinue)
        if ($remaining.Count -eq 0) { return }
        Start-Sleep -Milliseconds 100
    } while ([DateTime]::UtcNow -lt $until)
    throw '古い表示用接続が終了しません。ターミナルを確認してください。'
}

Start-MapHelper 'serve_live_map_windows.py'
Start-MapHelper 'native_map_relay.py'

if (-not $EnsureStarted -and (Test-MapEndpoint 'http://127.0.0.1:8767/status') -and
    (Test-LiveMapStream 'http://127.0.0.1:8766/state')) {
    Write-Host '新しい点群と地図が届いています。'
    Start-Process 'http://127.0.0.1:8766/'
    return
}

# A healthy upstream with a stale local file needs only this project's relay.
if (-not $EnsureStarted -and (Test-LiveMapStream 'http://127.0.0.1:8768/state')) {
    Start-MapHelper 'native_map_relay.py' -Restart
    Start-Sleep -Seconds 2
    if (Test-LiveMapStream 'http://127.0.0.1:8766/state') {
        Start-Process 'http://127.0.0.1:8766/'
        return
    }
}

Write-Host '点群の受信とUSB接続を確認し、必要な接続だけ復旧します。'
if ((Test-MapEndpoint 'http://127.0.0.1:8767/status') -and (Test-MapEndpoint 'http://127.0.0.1:8768/state')) {
    # Keep an existing responsive tunnel; recover acquisition through a short SSH.
    & $mapSsh -T -o ConnectTimeout=8 -o ServerAliveInterval=10 -o ServerAliveCountMax=2 `
        mirs2601@100.110.57.46 $remoteRecovery
    if ($LASTEXITCODE -ne 0) { throw '点群の復旧が完了していません。直前のメッセージを確認してください。' }
    Start-Sleep -Seconds 1
    if (-not (Test-LiveMapStream 'http://127.0.0.1:8766/state')) {
        Start-MapHelper 'native_map_relay.py' -Restart
        Start-Sleep -Seconds 2
    }
    if (-not (Test-LiveMapStream 'http://127.0.0.1:8766/state')) {
        throw 'Piの受信は復旧しましたが、PCで点群更新を確認できません。表示ログを確認してください。'
    }
    Start-Process 'http://127.0.0.1:8766/'
    return
}

Stop-StaleMapForward
Start-Process 'http://127.0.0.1:8766/'
Write-Host 'パスワードを入力してください。表示中はこのターミナルを開いたままにしてください。'
& $mapSsh -T -o ConnectTimeout=8 -o ExitOnForwardFailure=yes -o ServerAliveInterval=10 -o ServerAliveCountMax=2 `
    -L 127.0.0.1:8767:127.0.0.1:8767 -L 127.0.0.1:8768:127.0.0.1:8768 `
    mirs2601@100.110.57.46 $remoteSession
if ($LASTEXITCODE -ne 0) { throw '表示用接続が終了しました。原因を確認し、MIRS.ps1 viewを再実行してください。' }
