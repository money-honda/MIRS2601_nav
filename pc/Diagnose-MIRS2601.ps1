param([switch]$Json)
$ErrorActionPreference = 'Stop'
$ProgressPreference = 'SilentlyContinue'
. (Join-Path $PSScriptRoot 'LiveMapHealth.ps1')

function Get-MirsDisplayDiagnosis {
    param([bool]$UpstreamReachable, [bool]$UpstreamFresh, [bool]$LocalFresh)
    if (-not $UpstreamReachable) {
        return [pscustomobject]@{
            code = 'display_connection_unavailable'
            message = 'PCからPiの地図配信へ接続できません。表示用SSH接続、またはPiの配信処理を確認してください。'
            action = 'MIRS.ps1 view で表示用の接続を確認してください。'
        }
    }
    if (-not $UpstreamFresh) {
        return [pscustomobject]@{
            code = 'upstream_scan_stale'
            message = 'Piの地図配信には接続できますが、新しい点群が届いていません。Pi側のLiDAR・USB・点群処理を確認してください。'
            action = 'Piの make status とUSB認識を確認してください。PCの接続切れだけでは説明できない状態です。'
        }
    }
    if (-not $LocalFresh) {
        return [pscustomobject]@{
            code = 'pc_relay_stale'
            message = 'Piから新しい点群は届いていますが、PCの画面配信への反映が止まっています。'
            action = 'MIRS.ps1 view でPC側の表示中継を復旧してください。'
        }
    }
    return [pscustomobject]@{
        code = 'streams_healthy'
        message = 'PiからPCの地図画面の配信まで、新しい点群が届いています。'
        action = '画面だけ止まっている場合は、ブラウザーの地図画面を更新してください。'
    }
}

function Invoke-MirsDisplayDiagnosis {
    $mirsReachable = $false
    try {
        $mirsResponse = Invoke-WebRequest -UseBasicParsing -Uri 'http://127.0.0.1:8768/state' -TimeoutSec 3
        $mirsReachable = ($mirsResponse.StatusCode -eq 200)
    } catch {}
    $mirsUpstreamFresh = $false
    $mirsLocalFresh = $false
    if ($mirsReachable) {
        $mirsUpstreamFresh = Test-LiveMapStream 'http://127.0.0.1:8768/state'
        $mirsLocalFresh = Test-LiveMapStream 'http://127.0.0.1:8766/state'
    }
    $mirsDiagnosis = Get-MirsDisplayDiagnosis $mirsReachable $mirsUpstreamFresh $mirsLocalFresh
    return [pscustomobject]@{
        checked_at = [DateTimeOffset]::Now.ToString('o')
        code = $mirsDiagnosis.code
        message = $mirsDiagnosis.message
        action = $mirsDiagnosis.action
        upstream_reachable = $mirsReachable
        upstream_stream_fresh = $mirsUpstreamFresh
        pc_stream_fresh = $mirsLocalFresh
        motion_requested = $false
    }
}

if ($MyInvocation.InvocationName -ne '.') {
    $mirsResult = Invoke-MirsDisplayDiagnosis
    if ($Json) {
        $mirsResult | ConvertTo-Json -Depth 4
    } else {
        Write-Host $mirsResult.message
        Write-Host $mirsResult.action
        Write-Host ('記録用コード: ' + $mirsResult.code)
        Write-Host 'この診断は接続の読み取りのみです。走行・再起動・停止解除は行いません。'
    }
}
