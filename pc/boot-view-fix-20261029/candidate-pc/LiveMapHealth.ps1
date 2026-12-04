# Pure payload validation is separate from network/process recovery for testing.
function Test-LiveMapPayload {
    param($State, [double]$Now)
    if ($null -eq $State -or $null -eq $State.map -or $null -eq $State.scan -or $null -eq $State.scan_in_map) { return $false }
    if ($State.server_name -ne 'live_map_http_readonly') { return $false }
    if ($null -ne $State.server_time) { $Now = [double]$State.server_time }
    $scanAge = $Now - [double]$State.scan_received_at
    $projectionAge = $Now - [double]$State.scan_in_map_received_at
    return ($scanAge -ge 0 -and $scanAge -lt 3 -and $projectionAge -ge 0 -and $projectionAge -lt 3)
}

function Get-LiveMapSample {
    param([string]$Url)
    try {
        $state = Invoke-RestMethod -Uri $Url -TimeoutSec 3
        $now = ([DateTimeOffset]::UtcNow.ToUnixTimeMilliseconds()) / 1000.0
        if (-not (Test-LiveMapPayload $state $now)) { return $null }
        return ('{0}:{1}' -f $state.scan.header.stamp.sec, $state.scan.header.stamp.nanosec)
    } catch { return $null }
}

function Test-LiveMapStream {
    param([string]$Url)
    $first = Get-LiveMapSample $Url
    if ($null -eq $first) { return $false }
    Start-Sleep -Milliseconds 650
    $second = Get-LiveMapSample $Url
    return ($null -ne $second -and $first -ne $second)
}

function Test-MirsForwardOwner {
    param($Process)
    if ($null -eq $Process -or $Process.Name -ne 'ssh.exe' -or -not $Process.CommandLine) { return $false }
    $line = $Process.CommandLine
    return ($line.Contains('mirs2601@100.110.57.46') -and
        $line.Contains('127.0.0.1:8767:127.0.0.1:8767') -and
        $line.Contains('127.0.0.1:8768:127.0.0.1:8768') -and
        ($line.Contains('start_native_map_http.py') -or $line.Contains('recover-view') -or $line.Contains('view-session')))
}
