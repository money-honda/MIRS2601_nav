#!/usr/bin/env bash
# Stop the MIRS stress evaluation server started by start.sh (Jetson: ~/stress/tls). Usage: ./stop.sh
# ponytail: SIGTERM then SIGKILL after 10 s; the server keeps no state, so nothing needs flushing.
cd "$(dirname "$0")"
pids=$({ cat server.pid 2>/dev/null; pgrep -f 'stress_server_tls\.py'; } | sort -un)
if [ -z "$pids" ]; then echo "not running"; rm -f server.pid; exit 0; fi
kill $pids 2>/dev/null
for _ in $(seq 10); do pgrep -f 'stress_server_tls\.py' >/dev/null || break; sleep 1; done
if pgrep -f 'stress_server_tls\.py' >/dev/null; then
  echo "still running after 10 s: SIGKILL"; pkill -9 -f 'stress_server_tls\.py'
fi
rm -f server.pid
echo "stopped"
