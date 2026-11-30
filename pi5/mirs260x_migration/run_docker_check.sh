#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
sudo -v
compose=(sudo -n docker compose --progress plain -f compose.pi.yaml --profile check)
cleanup() {
  "${compose[@]}" stop -t 15 check >/dev/null 2>&1 || true
  "${compose[@]}" rm -f check >/dev/null 2>&1 || true
}
trap cleanup EXIT
"${compose[@]}" up -d check
ready=false
for i in $(seq 1 60); do
  "${compose[@]}" logs --no-color check > offline-docker.log 2>&1
  if [ "$(grep -c 'Managed nodes are active' offline-docker.log || true)" -ge 2 ]; then
    ready=true
    break
  fi
  sleep 1
done
if [ "$ready" != true ]; then
  tail -n 40 offline-docker.log
  exit 1
fi
timeout --kill-after=5s 90 "${compose[@]}" exec --interactive=false -T check bash -c \
  'source /ws/install/setup.bash && python3 /ws/src/mirs/scripts/offline_verify.py' </dev/null \
  | tee offline-docker-verification.json
