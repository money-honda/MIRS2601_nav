"""Configuration for the independent interaction app (Python 3.10+)."""
import json
import math
import re
import sys
from pathlib import Path


def number(value, name, minimum=0, strict=False):
    if type(value) not in (int, float) or not math.isfinite(value):
        raise ValueError(f'{name}: 有限の数値を指定してください')
    if value < minimum or strict and value == minimum:
        raise ValueError(f'{name}: {minimum}より大きい値が必要です')
    return float(value)


def load_config(path, mode=None):
    path = Path(path).resolve()
    cfg = json.loads(path.read_text(encoding='utf-8'))
    cfg['base_dir'] = str(path.parent)
    cfg['mode'] = mode or cfg.get('mode', 'demo')
    if cfg['mode'] not in ('demo', 'live'):
        raise ValueError('mode は demo または live です')
    for key in ('content_dir', 'data_dir'):
        cfg[key] = str((path.parent / cfg[key]).resolve())
    cfg['heartbeat_timeout_s'] = number(cfg.get('heartbeat_timeout_s', 4), 'heartbeat_timeout_s', 1, True)
    cfg['navigation_timeout_s'] = number(cfg.get('navigation_timeout_s', 120), 'navigation_timeout_s', 0, True)
    cfg['analysis_timeout_s'] = number(cfg.get('analysis_timeout_s', 120), 'analysis_timeout_s', 0, True)
    games = cfg.get('games', [])
    if not games:
        raise ValueError('games に少なくとも1つ登録してください')
    ids = []
    for game in games:
        if not re.fullmatch(r'[a-zA-Z0-9_-]{1,48}', game.get('id', '')):
            raise ValueError('ゲームIDには英数字・_・-を使ってください')
        ids.append(game['id'])
        if not isinstance(game.get('title'), str):
            raise ValueError('ゲームのtitleが必要です')
    if len(ids) != len(set(ids)):
        raise ValueError('ゲームIDが重複しています')
    root = Path(cfg['content_dir'])
    for relative in [cfg['survey_html']] + [g['html'] for g in games]:
        target = (root / relative).resolve()
        if not target.is_relative_to(root) or target.suffix.lower() != '.html' or not target.is_file():
            raise ValueError(f'HTMLが見つかりません: {relative}')
    if not isinstance(cfg.get('analysis_command'), list) or not all(isinstance(x, str) for x in cfg['analysis_command']):
        raise ValueError('analysis_command は引数を並べた配列です')
    if cfg['mode'] == 'live' and not cfg['analysis_command']:
        raise ValueError('実機モードにはanalysis_commandの設定が必要です。READMEを参照してください')
    return cfg


def analysis_command(cfg, output_dir):
    replacements = {'python': sys.executable, 'app_dir': cfg['base_dir'], 'output_dir': str(output_dir)}
    return [part.format_map(replacements) for part in cfg['analysis_command']]
