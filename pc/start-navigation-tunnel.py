"""Forward only loopback navigation HTTP over the existing authenticated SSH master."""
import os,subprocess,urllib.request,json,socket,stat
from pathlib import Path
def tunnel_ready():
    try:
        with urllib.request.urlopen('http://127.0.0.1:8767/status',timeout=.5) as response:
            return 'state' in json.load(response)
    except (OSError,ValueError):
        try:
            with socket.create_connection(('127.0.0.1',8767),timeout=.3):return True
        except OSError:return False
def ensure_tunnel():
    if tunnel_ready():return True
    candidates=[os.environ.get('MIRS_SSH_CONTROL','/tmp/mirs2601-codex-20261013')]
    candidates+= [str(p) for p in sorted(Path('/tmp').glob('mirs2601-codex-*'),key=lambda p:p.stat().st_mtime,reverse=True) if stat.S_ISSOCK(p.stat().st_mode)]
    for control in dict.fromkeys(candidates):
        try:
            check=subprocess.run(['ssh','-S',control,'-O','check','mirs2601@100.110.57.46'],capture_output=True,text=True,timeout=2)
            if check.returncode:continue
            result=subprocess.run(['ssh','-S',control,'-O','forward','-L','127.0.0.1:8767:127.0.0.1:8767',
                                   '-o','ExitOnForwardFailure=yes','mirs2601@100.110.57.46'],capture_output=True,text=True,timeout=5)
            if result.returncode==0 or tunnel_ready():
                print('Navigation tunnel ready: 127.0.0.1:8767',flush=True);return True
        except (OSError,subprocess.TimeoutExpired):continue
    print('No authenticated SSH connection; run MIRS.ps1 view again.',flush=True);return False

if __name__=='__main__':
    if not ensure_tunnel():raise SystemExit(1)
