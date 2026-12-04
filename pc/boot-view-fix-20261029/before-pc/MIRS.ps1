param(
    [ValidateSet('up','lidar','agent','map','nav','view','status','save','release')]
    [string]$Command = 'up'
)
$ErrorActionPreference = 'Stop'
if ($Command -ne 'view') {
    & (Join-Path $env:WINDIR 'System32/OpenSSH/ssh.exe') -o ConnectTimeout=8 mirs2601@100.110.57.46 "cd /home/mirs2601/mirs260x_migration && make $Command"
    if ($LASTEXITCODE -ne 0) { throw 'Piの起動・保存処理に失敗しました。表示された内容を確認してください。' }
}
if ($Command -in @('up','view')) {
    & (Join-Path $PSScriptRoot 'Open-MIRS2601-LiveMap.ps1')
}
