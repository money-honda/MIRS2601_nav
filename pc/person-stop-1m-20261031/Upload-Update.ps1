$ErrorActionPreference = 'Stop'
$archivePath = Join-Path $PSScriptRoot 'person-stop-1m-20261031.zip'
if (-not (Test-Path -LiteralPath $archivePath)) { throw "Update archive missing: $archivePath" }

Write-Host 'Upload the person-approach stop-distance update. Enter the Pi SSH password when asked.'
& ssh mirs2601@100.110.57.46 'mkdir -p /home/mirs2601/mirs260x_migration/updates'
if ($LASTEXITCODE -ne 0) { throw 'Could not connect to the Pi. No update applied.' }
& scp $archivePath 'mirs2601@100.110.57.46:/home/mirs2601/mirs260x_migration/updates/person-stop-1m-20261031.zip'
if ($LASTEXITCODE -ne 0) { throw 'Upload failed. No update applied.' }

$remoteCommand = 'cd /home/mirs2601/mirs260x_migration && source /opt/ros/jazzy/setup.bash && source install/setup.bash && export ROS_DOMAIN_ID=90 RMW_IMPLEMENTATION=rmw_fastrtps_cpp FASTRTPS_DEFAULT_PROFILES_FILE=/home/mirs2601/mirs260x_migration/tools/lidar-tailscale/fastdds.xml && python3 -m zipfile -e updates/person-stop-1m-20261031.zip updates/person-stop-1m-20261031 && python3 updates/person-stop-1m-20261031/apply_update.py'
& ssh -t mirs2601@100.110.57.46 "bash -lc '$remoteCommand'"
if ($LASTEXITCODE -ne 0) { throw 'Update did not complete. Read the Pi error and apply-result.json before retrying.' }
Write-Host 'Update complete: person-approach stop distance is 1.0 m. No controller was started.'
