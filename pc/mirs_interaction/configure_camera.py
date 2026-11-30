"""Connect a complete local mental-detect checkout; does not run it."""
import argparse
import json
from pathlib import Path
from mental_detect_adapter import instrument


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--source', required=True)
    p.add_argument('--config', default=str(Path(__file__).with_name('interaction_settings.json')))
    p.add_argument('--output', default=str(Path(__file__).with_name('interaction_settings.local.json')))
    p.add_argument('--overwrite', action='store_true')
    a = p.parse_args()
    source = Path(a.source).resolve()
    if not source.is_file() or not (source.parent / 'config.py').is_file():
        p.error('peroson_detect.py と config.py のある完全なフォルダーを指定してください')
    instrument(source.read_text(encoding='utf-8-sig'), str(source))
    output = Path(a.output).resolve()
    if output.exists() and not a.overwrite:
        p.error('設定が既にあります。更新する場合は --overwrite を指定してください')
    config_path = Path(a.config).resolve()
    cfg = json.loads(config_path.read_text(encoding='utf-8'))
    for key in ('content_dir', 'data_dir'):
        cfg[key] = str((config_path.parent / cfg[key]).resolve())
    cfg['mode'] = 'demo'
    cfg['analysis_command'] = ['{python}', str(Path(__file__).with_name('mental_detect_adapter.py').resolve()), '--source', str(source),
                               '--output-dir', '{output_dir}', '--seconds', '10', '--min-samples', '8']
    output.write_text(json.dumps(cfg, ensure_ascii=False, indent=2), encoding='utf-8')
    print('Saved: ' + str(output))
    print('Mode remains demo. Use --mode live explicitly only for real operation.')


if __name__ == '__main__':
    main()
