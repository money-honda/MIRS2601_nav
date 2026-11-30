"""Fix misleading duration text only; keep all drive settings unchanged."""
from pathlib import Path
import hashlib,json,subprocess,sys,zipfile
ROOT=Path('/home/mirs2601/mirs260x_migration');HERE=ROOT/'updates/motor-diagnosis-20261027'
sys.path.insert(0,str(ROOT/'tools'))
path='tools/pin_navigation.py';expected=json.loads((HERE/'baseline.json').read_text())[path]
assert hashlib.sha256((ROOT/path).read_bytes()).hexdigest()==expected
from live_view_recovery import require_idle
require_idle(ROOT)
backup=ROOT/'backups/before-timeout-message-fix-20261027.zip'
if backup.exists():raise RuntimeError('Backup exists; inspect before retry')
with zipfile.ZipFile(backup,'w',zipfile.ZIP_DEFLATED) as z:z.write(ROOT/path,path)
source=(ROOT/path).read_text()
source=source.replace("raise ValueError('移動時間の上限（20分）に達しました')","raise ValueError(f'移動時間の上限（{MAX_GOAL_TIME:g}秒）に達しました')")
source=source.replace("self.finish('error','2分間移動できないため強制停止しました。目的地を指定し直してください')","self.finish('error',f'{STALL_TIMEOUT:g}秒間移動できないため停止しました。目的地を指定し直してください')")
compile(source,str(ROOT/path),'exec')
temp=(ROOT/path).with_suffix('.duration-new');temp.write_text(source);temp.replace(ROOT/path)
subprocess.run(['bash','tools/mirs-command.sh','reload-motion'],cwd=ROOT,check=True)
print('Duration labels fixed; output gains, limits and stop timeouts unchanged')
