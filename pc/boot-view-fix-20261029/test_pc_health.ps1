$ErrorActionPreference = 'Stop'
. (Join-Path $PSScriptRoot 'candidate-pc/LiveMapHealth.ps1')
$count = 0
function Assert-Equal($Actual, $Expected, [string]$Name) {
    if ($Actual -ne $Expected) { throw "Failed: $Name" }
    $script:count += 1
}
function New-State {
    return @{ server_name='live_map_http_readonly'; map=@{}; scan=@{header=@{stamp=@{sec=10;nanosec=1}}}; scan_in_map=@{}; scan_received_at=99.0; scan_in_map_received_at=99.0 }
}
$state=New-State
Assert-Equal (Test-LiveMapPayload $state 100) $true 'fresh'
foreach ($field in @('map','scan','scan_in_map')) {
    $state=New-State; $state[$field]=$null
    Assert-Equal (Test-LiveMapPayload $state 100) $false "missing-$field"
}
foreach ($field in @('scan_received_at','scan_in_map_received_at')) {
    foreach ($value in @(0,90,101)) {
        $state=New-State; $state[$field]=$value
        Assert-Equal (Test-LiveMapPayload $state 100) $false "stale-or-future-$field-$value"
    }
}
$state=New-State; $state.server_time=100
Assert-Equal (Test-LiveMapPayload $state 50000) $true 'remote-clock'
$state=New-State; $state.server_name='other'
Assert-Equal (Test-LiveMapPayload $state 100) $false 'foreign-exporter'
$valid=[pscustomobject]@{Name='ssh.exe';CommandLine='ssh -L 127.0.0.1:8767:127.0.0.1:8767 -L 127.0.0.1:8768:127.0.0.1:8768 mirs2601@100.110.57.46 start_native_map_http.py'}
Assert-Equal (Test-MirsForwardOwner $valid) $true 'owned-old-forward'
$valid.CommandLine=$valid.CommandLine.Replace('start_native_map_http.py','recover-view')
Assert-Equal (Test-MirsForwardOwner $valid) $true 'owned-new-forward'
$valid.CommandLine=$valid.CommandLine.Replace('recover-view','view-session')
Assert-Equal (Test-MirsForwardOwner $valid) $true 'owned-startup-session'
foreach ($value in @('ssh unrelated','ssh -L 8768 elsewhere start_native_map_http.py')) {
    Assert-Equal (Test-MirsForwardOwner ([pscustomobject]@{Name='ssh.exe';CommandLine=$value})) $false 'foreign-forward'
}
foreach ($name in @('Open-MIRS2601-LiveMap.ps1','LiveMapHealth.ps1','MIRS.ps1')) {
    $tokens=$null;$errors=$null
    [void][System.Management.Automation.Language.Parser]::ParseFile((Join-Path $PSScriptRoot "candidate-pc/$name"),[ref]$tokens,[ref]$errors)
    Assert-Equal $errors.Count 0 "syntax-$name"
}
# Execute the actual stream checker with a controlled transport and no sleeping.
function Start-Sleep { param([int]$Milliseconds) }
$script:samples=@('1:1','1:1');$script:index=0
function Get-LiveMapSample { param($Url);$value=$script:samples[$script:index];$script:index+=1;return $value }
Assert-Equal (Test-LiveMapStream 'test') $false 'frozen-stamp'
$script:samples=@('1:1','1:2');$script:index=0
Assert-Equal (Test-LiveMapStream 'test') $true 'advancing-stamp'
$script:samples=@($null,'1:2');$script:index=0
Assert-Equal (Test-LiveMapStream 'test') $false 'missing-stream'
$opener=Get-Content (Join-Path $PSScriptRoot 'candidate-pc/Open-MIRS2601-LiveMap.ps1') -Raw
Assert-Equal ($opener.Contains('prepare-view')) $true 'prepares-missing-stack'
Assert-Equal ($opener.Contains('view-session')) $true 'uses-persistent-session'
Assert-Equal ($opener.Contains('sleep infinity')) $false 'no-orphan-infinite-sleep'
$entry=Get-Content (Join-Path $PSScriptRoot 'candidate-pc/MIRS.ps1') -Raw
Assert-Equal ($entry.Contains("-notin @('up','view')")) $true 'up-uses-prepared-view'
Assert-Equal ($entry.Contains('-EnsureStarted')) $true 'up-ensures-full-stack'
Write-Output "Passed $count PC health and ownership checks."
