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


# STAI-6 (Marteau & Bekker): items 1, 6, 14, 15, 16, 17 of the 20-item list, in that order.
STAI6_ITEMS = (1, 6, 14, 15, 16, 17)


def to_stai6(project):
    """Cut the 20-question UI3 down to the six STAI-6 questions (rows, submit row and notice move up)."""
    stage = next(target for target in project['targets'] if target['isStage'])
    for value in stage['lists'].values():
        if value[0] == '質問':
            value[1] = [value[1][i - 1] for i in STAI6_ITEMS] + ['']
        elif value[0] == '選択':
            value[1] = ['1.5'] * len(STAI6_ITEMS)
    count = str(len(STAI6_ITEMS))
    changed = 0
    row_condition = None
    for target in project['targets']:
        blocks = target['blocks']
        for block in blocks.values():
            if not isinstance(block, dict):
                continue
            inputs, opcode = block['inputs'], block['opcode']
            if opcode in ('operator_lt', 'operator_equals') and inputs.get('OPERAND2') == [1, [10, '20']]:
                inputs['OPERAND2'] = [1, [10, count]]
                changed += 1
            elif opcode == 'control_repeat' and inputs['TIMES'] == [1, [6, '20']]:
                inputs['TIMES'] = [1, [6, count]]
                changed += 1
            elif opcode == 'operator_multiply' and inputs.get('NUM1') == [1, [4, '20']]:
                inputs['NUM1'] = [1, [4, count]]
                changed += 1
            elif opcode == 'operator_multiply' and inputs.get('NUM1') == [1, [4, '21.5']]:
                inputs['NUM1'] = [1, [4, '7.5']]
                changed += 1
            elif opcode == 'control_if_else' and 'CONDITION' in inputs and isinstance(inputs['CONDITION'][1], str):
                condition = blocks.get(inputs['CONDITION'][1])
                if (isinstance(condition, dict) and condition['opcode'] == 'operator_and'
                        and target['name'].endswith('1') and condition['inputs']['OPERAND1'][1] in blocks
                        and blocks[condition['inputs']['OPERAND1'][1]]['inputs'].get('OPERAND1') == [1, [10, '-1']]):
                    row_condition = (target, block, condition)
    if changed != 7 + 1 or row_condition is None:  # 2 lt + 1 repeat + 3 multiply + 1 equals + notice row
        raise ValueError('UI3の構造が想定と違います。STAI-6化の対象を確認してください')
    target, block, condition = row_condition
    blocks = target['blocks']
    ids = {id(value): key for key, value in blocks.items()}
    id_reporter = next(b['inputs']['OPERAND1'][1] for b in blocks.values()
                       if isinstance(b, dict) and b['opcode'] == 'operator_equals'
                       and isinstance(b['inputs']['OPERAND1'][1], list) and b['inputs']['OPERAND1'][1][1] == 'id')
    blocks['stai6_lt'] = dict(opcode='operator_lt', next=None, parent='stai6_and', inputs={
        'OPERAND1': [3, id_reporter, [10, '']], 'OPERAND2': [1, [10, count]]}, fields={}, shadow=False, topLevel=False)
    blocks['stai6_and'] = dict(opcode='operator_and', next=None, parent=ids[id(block)], inputs={
        'OPERAND1': [2, ids[id(condition)]], 'OPERAND2': [2, 'stai6_lt']}, fields={}, shadow=False, topLevel=False)
    condition['parent'] = 'stai6_and'
    block['inputs']['CONDITION'] = [2, 'stai6_and']
    return project


def encode_project(source, project):
    """Put a changed project.json back into the TurboWarp export's base85 chunk."""
    match = re.search(r'<script data="([^"]+)">(\s*decodeChunk\()(\d+)\)', source)
    old = io.BytesIO(base85_bytes(match.group(1)))
    out = io.BytesIO()
    with zipfile.ZipFile(old) as src, zipfile.ZipFile(out, 'w', zipfile.ZIP_DEFLATED) as dst:
        for item in src.infolist():
            data = json.dumps(project, ensure_ascii=False, separators=(',', ':')).encode('utf-8')                 if item.filename == 'project.json' else src.read(item.filename)
            dst.writestr(item.filename, data)
    raw = out.getvalue()
    padded = raw + b'\x00' * (-len(raw) % 4)
    chars = []
    for (value,) in struct.iter_unpack('<I', padded):
        for _ in range(5):
            value, digit = divmod(value, 85)
            chars.append(chr(42 + digit))
    chunk = ''.join(chars).translate(str.maketrans('<>', '()'))
    source = source[:match.start(1)] + html.escape(chunk, quote=True) + source[match.end(1):]
    source = re.sub(r'(decodeChunk\()\d+(\)</script>)', lambda m: m.group(1) + str(len(raw)) + m.group(2), source, count=1)
    source = re.sub(r'new ArrayBuffer\(\d+\)', f'new ArrayBuffer({len(padded)})', source, count=1)
    source = re.sub(r'projectDecodeIndex / \d+\)', f'projectDecodeIndex / {len(raw)})', source, count=1)
    return source


def base85_bytes(attribute):
    encoded = html.unescape(attribute).translate(str.maketrans('()', '<>'))
    decoded = bytearray()
    for offset in range(0, len(encoded), 5):
        value = sum((ord(char) - 42) * 85**index for index, char in enumerate(encoded[offset:offset + 5]))
        decoded.extend(struct.pack('<I', value))
    return bytes(decoded)


def prepare(source_path):
    original = source_path.read_bytes()
    source = original.decode('utf-8-sig')
    project = embedded_project(source)
    to_stai6(project)
    source = encode_project(source, project)
    stage = next(target for target in project['targets'] if target['isStage'])
    answers = next(key for key, value in stage['lists'].items() if value[0] == '選択')
    notice = next(key for key, value in stage['variables'].items() if value[0] == '注意')
    questions = next(value[1] for value in stage['lists'].values() if value[0] == '質問')
    success = '送信しました！ご協力ありがとうございます！'
    if len([question for question in questions if question.strip()]) != len(STAI6_ITEMS) or not any(
        isinstance(block, dict) and block['opcode'] == 'data_setvariableto'
        and block['fields'].get('VARIABLE') == ['注意', notice]
        and block['inputs'].get('VALUE') == [1, [10, success]]
        for target in project['targets'] for block in target['blocks'].values()
    ):
        raise ValueError('UI3の設問数または送信処理が変わっています。接続仕様を確認してください')
    source, cloud_count = re.subn(r'^\s*scaffolding\.addCloudProvider\([^\n]+\);', '', source, flags=re.M)
    if cloud_count != 1 or not re.search(r'</body>\s*</html>\s*$', source):
        raise ValueError('Unsupported TurboWarp export')
    schema = dict(id='ui3-stai6', question_count=len(STAI6_ITEMS), answers_id=answers, notice_id=notice,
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
