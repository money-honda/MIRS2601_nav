"""Apply prepared Pi sources before make up. Does not start any services."""
import argparse,datetime,hashlib,json,os,shutil,sys,tempfile
from pathlib import Path

PI_FILES=('robot_geometry.py','navigation_policy.py','front_obstacle_logic.py','front_obstacle_stop.py','live_scan_safety.py',
          'pin_nav_core.py','pin_navigation.py','dynamic_map.py')
PAYLOAD=Path(__file__).resolve().parent


def running(root):
    if not Path('/proc').is_dir():raise RuntimeError('Pi/Linux上で実行してください')
    found=[]
    for proc in Path('/proc').iterdir():
        if not proc.name.isdigit():continue
        try:
            args=(proc/'cmdline').read_bytes().decode().split('\0')
            cwd=(proc/'cwd').resolve()
        except (OSError,UnicodeError):continue
        for arg in args:
            if Path(arg).name not in PI_FILES:continue
            path=Path(arg) if Path(arg).is_absolute() else cwd/arg
            if path.resolve()==root/'tools'/Path(arg).name:found.append((proc.name,Path(arg).name))
    return found


def apply_files(root):
    tools=root/'tools';firmware=root/'firmware/mirs_esp_pio/src/main.cpp'
    if not tools.is_dir() or not firmware.is_file():raise RuntimeError('MIRSプロジェクトの場所を確認してください')
    if '"/cmd_vel_safe"' not in firmware.read_text():raise RuntimeError('ESPの入力トピックがcmd_vel_safeの構成を対象とします')
    manifest=json.loads((PAYLOAD/'navigation-update-manifest.json').read_text())
    for name in PI_FILES:
        data=(PAYLOAD/name).read_bytes()
        if hashlib.sha256(data).hexdigest()!=manifest['sha256'][name]:raise RuntimeError('パッケージの検証失敗: '+name)
        compile(data,str(PAYLOAD/name),'exec')
    backup=root/'backups'/('navigation-'+datetime.datetime.now().strftime('%Y%m%d-%H%M%S-%f'))
    backup.mkdir(parents=True,exist_ok=False)
    existed={name:(tools/name).exists() for name in PI_FILES}
    for name in PI_FILES:
        if existed[name]:shutil.copy2(tools/name,backup/name)
    changed=[]
    try:
        for name in PI_FILES:
            with tempfile.NamedTemporaryFile(dir=tools,delete=False) as staged:
                staged.write((PAYLOAD/name).read_bytes());temporary=Path(staged.name)
            os.chmod(temporary,0o644);os.replace(temporary,tools/name);changed.append(name)
    except BaseException:
        for name in reversed(changed):
            if existed[name]:shutil.copy2(backup/name,tools/name)
            else:(tools/name).unlink(missing_ok=True)
        raise
    return backup


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root',default='/home/mirs2601/mirs260x_migration')
    parser.add_argument('--apply',action='store_true');args=parser.parse_args();root=Path(args.root).resolve()
    if not args.apply:
        print('反映対象: '+', '.join(PI_FILES));print('起動前に --apply を付けると反映します。走行や地図リセットは行いません。');return
    active=running(root)
    if active:raise RuntimeError('対象処理が稼働中です。地図を保存し、停止後またはPi再起動後のmake up前に反映してください: '+str(active))
    backup=apply_files(root)
    print('ソースを反映しました。元ファイル: '+str(backup))
    print('サービスは起動していません。機体を静止させ、モーター電源を外した状態で make up と通信確認を行ってください。')


if __name__=='__main__':
    try:main()
    except (OSError,ValueError,RuntimeError) as error:sys.exit(str(error))
