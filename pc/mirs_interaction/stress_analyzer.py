"""Run a configured camera program; demo values are always explicitly marked."""
import json
import math
import os
import signal
import subprocess
import time
from pathlib import Path
from interaction_config import analysis_command


def validate_result(result, allow_simulated=False):
    if not isinstance(result, dict) or result.get('face_detected') is not True:
        raise ValueError('顔を確認できる測定結果がありません')
    score = result.get('stress_index')
    if type(score) not in (int, float) or not math.isfinite(score) or not 0 <= score <= 100:
        raise ValueError('stress_index は0〜100の有限の数値です')
    if not isinstance(result.get('method'), str) or not result['method']:
        raise ValueError('測定方法methodが必要です')
    if result.get('simulated') is not False and not allow_simulated:
        raise ValueError('実機モードでは模擬の測定値を使用できません')
    if len(json.dumps(result, allow_nan=False)) > 32000:
        raise ValueError('測定結果は32KB以内のJSONです')
    return {**result, 'stress_index': float(score)}


class DemoAnalyzer:
    def analyze(self, output_dir, check_cancelled):
        for _ in range(5):
            check_cancelled()
            time.sleep(.06)
        return validate_result({'face_detected': True, 'stress_index': 35.0,
                               'method': 'demo_fixed_value', 'simulated': True}, True)


class CommandAnalyzer:
    def __init__(self, config):
        self.config = config

    def analyze(self, output_dir, check_cancelled):
        command = analysis_command(self.config, output_dir)
        deadline = time.monotonic() + self.config['analysis_timeout_s']
        proc = subprocess.Popen(command, cwd=self.config['base_dir'], stdout=subprocess.PIPE,
                                stderr=subprocess.PIPE, text=True, encoding='utf-8',
                                start_new_session=(os.name == 'posix'),
                                creationflags=subprocess.CREATE_NO_WINDOW if os.name == 'nt' else 0)
        try:
            while True:
                check_cancelled()
                if time.monotonic() >= deadline:
                    raise TimeoutError('表情認識の制限時間を超えました')
                try:
                    stdout, stderr = proc.communicate(timeout=.2)
                    break
                except subprocess.TimeoutExpired:
                    continue
            if proc.returncode:
                raise RuntimeError('表情認識を完了できません: ' + stderr[-1500:])
            if len(stdout) > 1024 * 1024:
                raise ValueError('表情認識の応答が大きすぎます')
            return validate_result(json.loads(stdout))
        finally:
            if proc.poll() is None:
                if os.name == 'posix':
                    os.killpg(proc.pid, signal.SIGTERM)
                else:
                    proc.terminate()
                try:
                    proc.communicate(timeout=3)
                except subprocess.TimeoutExpired:
                    if os.name == 'posix':
                        os.killpg(proc.pid, signal.SIGKILL)
                    else:
                        proc.kill()
                    proc.communicate()
