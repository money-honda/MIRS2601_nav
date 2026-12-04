"""Bounded adapter for maki235719/MIRS2601_mental-detect; source is not edited."""
import argparse
import ast
import contextlib
import hashlib
import json
import math
import numbers
import os
from pathlib import Path
import statistics
import sys
import time


class MeasurementComplete(Exception):
    pass


def instrument(source, filename='<mental-detect>'):
    tree = ast.parse(source, filename)
    mains = [n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name == 'main']
    if len(mains) != 1 or '_mirs_interaction_sample' in source:
        raise ValueError('対応するmain()を確認できません')

    class Tap(ast.NodeTransformer):
        count = 0

        def visit_Call(self, node):
            self.generic_visit(node)
            f = node.func
            if (isinstance(f, ast.Attribute) and isinstance(f.value, ast.Name)
                    and f.value.id == 'stress_history' and f.attr == 'append'
                    and len(node.args) == 1 and not node.keywords):
                self.count += 1
                return ast.copy_location(ast.Call(func=ast.Name(id='_mirs_interaction_sample', ctx=ast.Load()),
                       args=[ast.Name(id='stress_history', ctx=ast.Load()), node.args[0]], keywords=[]), node)
            return node

    tap = Tap()
    tap.visit(mains[0])
    if tap.count != 1:
        raise ValueError('元プログラムの記録形式が変わっています。接続箇所の再確認が必要です')
    return ast.fix_missing_locations(tree)


class Samples:
    def __init__(self, seconds, minimum, clock=time.monotonic):
        self.seconds, self.minimum, self.clock = seconds, minimum, clock
        self.started = None
        self.person = None
        self.rows = []

    def record(self, history, row):
        if len(row) != 11 or isinstance(row[3], bool) or not isinstance(row[3], numbers.Real) or not math.isfinite(row[3]) or not 0 <= row[3] <= 100:
            raise ValueError('元プログラムの測定データが不正です')
        if self.started is None:
            self.started, self.person = self.clock(), row[2]
        elif row[2] != self.person:
            raise ValueError('測定中に人物IDが変わりました。1人ずつ測定してください')
        history.append(row)
        self.rows.append(row)
        if self.clock() - self.started >= self.seconds and len(self.rows) >= self.minimum:
            raise MeasurementComplete()

    def result(self, source_hash):
        if not self.rows:
            raise ValueError('有効な顔の測定値がありません')
        return {'face_detected': True, 'stress_index': float(statistics.mean(r[3] for r in self.rows)),
                'method': 'MIRS2601_mental-detect_session_mean', 'simulated': False,
                'samples': len(self.rows), 'source_sha256': source_hash,
                'measured_seconds': self.clock() - self.started}


def run(source_path, output_dir, seconds=10, minimum=8, preview=False, model_dir=None):
    path = Path(source_path).resolve()
    if not (path.parent / 'config.py').is_file():
        raise ValueError('元リポジトリのconfig.pyが必要です。完全なフォルダーを指定してください')
    raw = path.read_bytes()
    tree = instrument(raw.decode('utf-8-sig'), str(path))
    output = Path(output_dir).resolve()
    output.mkdir(parents=True, exist_ok=True)
    os.environ['MIRS_DATA_DIR'] = str(output)
    # Share models between sessions; measurement outputs remain session-specific.
    os.environ['MIRS_MODEL_DIR'] = str(Path(model_dir).resolve() if model_dir else output.parent.parent / 'models')
    samples = Samples(seconds, minimum)
    namespace = {'__name__': '_mirs_mental_detect', '__file__': str(path),
                 '_mirs_interaction_sample': samples.record}
    sys.path.insert(0, str(path.parent))
    previous = Path.cwd()
    try:
        os.chdir(path.parent)
        with contextlib.redirect_stdout(sys.stderr):
            exec(compile(tree, str(path), 'exec'), namespace)
            loader = namespace['load_stress_config']

            def load_for_interaction(*args, **kwargs):
                loader(*args, **kwargs)
                # Questionnaire is handled by HTML, not the legacy console UI.
                namespace['RUN_MODE'] = 'run'

            namespace['load_stress_config'] = load_for_interaction
            if not preview:
                cv = namespace['cv2']
                cv.imshow = lambda *args, **kwargs: None
                cv.waitKey = lambda *args, **kwargs: -1
                cv.destroyAllWindows = lambda: None
            try:
                namespace['main']()
            except MeasurementComplete:
                return samples.result(hashlib.sha256(raw).hexdigest())
            raise ValueError('必要な測定時間・件数に達する前に認識処理が終了しました')
    finally:
        os.chdir(previous)
        sys.path.pop(0)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--source', required=True)
    p.add_argument('--output-dir', required=True)
    p.add_argument('--seconds', type=float, default=10)
    p.add_argument('--min-samples', type=int, default=8)
    p.add_argument('--model-dir')
    p.add_argument('--preview', action='store_true')
    a = p.parse_args()
    if not math.isfinite(a.seconds) or a.seconds <= 0 or a.min_samples < 1:
        p.error('測定時間と最低件数には正の値が必要です')
    try:
        result = run(a.source, a.output_dir, a.seconds, a.min_samples, a.preview, a.model_dir)
        print(json.dumps(result, ensure_ascii=False, allow_nan=False))
    except Exception as exc:
        print(f'カメラ接続エラー: {exc}', file=sys.stderr)
        return 2
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
