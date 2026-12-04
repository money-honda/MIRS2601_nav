"""Prepare a local copy of the supplied TurboWarp export. Keep the original intact."""
import argparse
import hashlib
import html
import io
import json
from pathlib import Path
import re
import struct
import zipfile


ROOT = Path(__file__).resolve().parent


def embedded_project(source):
    chunks = re.findall(r'<script data="([^"]+)">\s*decodeChunk', source)
    encoded = ''.join(html.unescape(chunk) for chunk in chunks).translate(str.maketrans('()', '<>'))
    if not encoded or len(encoded) % 5:
        raise ValueError("Unsupported TurboWarp project encoding")
    decoded = bytearray()
    for offset in range(0, len(encoded), 5):
        value = sum((ord(char) - 42) * 85**index for index, char in enumerate(encoded[offset:offset + 5]))
        decoded.extend(struct.pack('<I', value))
    with zipfile.ZipFile(io.BytesIO(decoded)) as archive:
        return json.loads(archive.read('project.json'))


def prepare(source_path):
    original = source_path.read_bytes()
    source = original.decode('utf-8-sig')
    project = embedded_project(source)
    stage = next(target for target in project['targets'] if target['isStage'])
    answers = next(key for key, value in stage['lists'].items() if value[0] == '選択')
    notice = next(key for key, value in stage['variables'].items() if value[0] == '注意')
    questions = next(value[1] for value in stage['lists'].values() if value[0] == '質問')
    success = '送信しました！ご協力ありがとうございます！'
    if len([question for question in questions if question.strip()]) != 20 or not any(
        isinstance(block, dict) and block['opcode'] == 'data_setvariableto'
        and block['fields'].get('VARIABLE') == ['注意', notice]
        and block['inputs'].get('VALUE') == [1, [10, success]]
        for target in project['targets'] for block in target['blocks'].values()
    ):
        raise ValueError('UI3の設問数または送信処理が変わっています。接続仕様を確認してください')
    source, cloud_count = re.subn(r'^\s*scaffolding\.addCloudProvider\([^\n]+\);', '', source, flags=re.M)
    if cloud_count != 1 or not re.search(r'</body>\s*</html>\s*$', source):
        raise ValueError('Unsupported TurboWarp export')
    schema = dict(id='ui3-20', question_count=20, answers_id=answers, notice_id=notice,
                  success=success, original_sha256=hashlib.sha256(original).hexdigest())
    injection = '<script id="mirs-survey-schema" type="application/json">' + json.dumps(schema, ensure_ascii=False) + '</script>\n'
    injection += '<script src="/survey-bridge.js"></script>\n'
    output = ROOT / 'content' / 'ui3.html'
    output.parent.mkdir(exist_ok=True)
    end = source.rindex('</body>')
    output.write_bytes((source[:end] + injection + source[end:]).encode('utf-8'))
    return output


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('source', type=Path)
    print(prepare(parser.parse_args().source))
