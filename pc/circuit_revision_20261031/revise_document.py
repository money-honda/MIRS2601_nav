from pathlib import Path
from copy import deepcopy
from hashlib import sha256
from zipfile import ZipFile
import json
from docx import Document
from docx.shared import RGBColor
from docx.oxml import OxmlElement
from docx.oxml.ns import qn
from lxml import etree

ROOT=Path(__file__).resolve().parent
WORKSPACE=ROOT.parent.parent
SOURCE=WORKSPACE/'outputs/flowchart_addition_20261031/自律移動について_フロー回路図追加版.docx'
PRIOR=WORKSPACE/'outputs/range_update_20261031/自律移動について_修正版.docx'
OUTPUT=ROOT/'自律移動について_回路図修正版.docx'
ASSETS=ROOT/'assets'
QA=ROOT/'qa'
QA.mkdir(exist_ok=True)

def patch_run_text(p,old,new):
    # Keep paragraph and run properties for unaffected source text.
    nodes=p._p.xpath('.//w:t')
    full=''.join(n.text or '' for n in nodes)
    if old not in full:return False
    assert full.count(old)==1
    start=full.index(old);end=start+len(old)
    offset=0;inserted=False
    for n in nodes:
        value=n.text or '';left=offset;right=left+len(value);offset=right
        a=max(start,left);b=min(end,right)
        if a>=b:continue
        n.text=value[:a-left]+(new if not inserted else '')+value[b-left:]
        inserted=True
    assert ''.join(n.text or '' for n in nodes)==full.replace(old,new,1)
    return True

source_hash=sha256(SOURCE.read_bytes()).hexdigest()
d=Document(SOURCE)
prior=Document(PRIOR)
original_prose=[p.text for p in d.paragraphs]
original_tables=[[[c.text for c in row.cells] for row in t.rows] for t in d.tables]
previous_table=next(t for t in prior.tables if t.cell(0,0).text=='信号名')
assert [c.text for c in previous_table.rows[0].cells]==['信号名','GPIO','接続先']
current_table=next(t for t in d.tables if t.cell(0,0).text=='信号名')
new_table=deepcopy(previous_table._tbl)
current_table._tbl.getparent().replace(current_table._tbl,new_table)

replacements=[
 ('物理非常停止はモーター電源の遮断系で行う。','非常停止は標準機の非常停止スイッチで行う。'),
 ('モーター用電源は各ドライバーの電源端子へ接続する。電源電圧は実機定格に合わせ、非常停止では外部回路で遮断する。モーター電流の戻り線は電源へ直接戻す。',
  '走行用24Vバッテリーから非常停止スイッチと電源スイッチング基板を経て、各MD10CのVM＋へ給電する。VM−は走行用電源の−端子へ戻す。'),
]
for old,new in replacements:
    assert sum(patch_run_text(p,old,new) for p in d.paragraphs)==1,old

shape=d.inline_shapes[2]
rid=shape._inline.graphic.graphicData.pic.blipFill.blip.embed
d.part.related_parts[rid]._blob=(ASSETS/'motor_circuit.png').read_bytes()
shape._inline.docPr.set('descr','ESP32 GPIO26から左MD10CのPWM端子2、GPIO27からDIR端子3へ接続。右はGPIO32からPWM、GPIO33からDIR。制御GND端子1と電源マイナスは共通GND。MG5標準機と同じく走行用24Vバッテリーから非常停止スイッチと電源スイッチング基板を経て各MD10Cへ給電。各ドライバーの出力AとBを四角形で示した対応するモーターの2端子に接続。')

reference=next(p for p in d.paragraphs if p.text.startswith('端子仕様'))
reference_index=d.paragraphs.index(reference) if reference in d.paragraphs else next(i for i,p in enumerate(d.paragraphs) if p._p is reference._p)
run=reference.add_run(' ／ ')
run.font.color.rgb=RGBColor(0,0,0)
rid=reference.part.relate_to('https://www2.denshi.numazu-ct.ac.jp/mirsdoc2/mirsmg5d/syst/num0002a/index.html',
                           'http://schemas.openxmlformats.org/officeDocument/2006/relationships/hyperlink',is_external=True)
h=OxmlElement('w:hyperlink');h.set(qn('r:id'),rid)
r=OxmlElement('w:r');pr=OxmlElement('w:rPr')
color=OxmlElement('w:color');color.set(qn('w:val'),'000000');pr.append(color)
size=OxmlElement('w:sz');size.set(qn('w:val'),'17');pr.append(size)
u=OxmlElement('w:u');u.set(qn('w:val'),'single');pr.append(u)
r.append(pr);t=OxmlElement('w:t');t.text='MG5システム構成';r.append(t);h.append(r);reference._p.append(h)

expected_prose=original_prose[:]
for old,new in replacements:
    expected_prose=[p.replace(old,new) for p in expected_prose]
assert [p.text for i,p in enumerate(d.paragraphs) if i!=reference_index]==[p for i,p in enumerate(expected_prose) if i!=reference_index]
expected_tables=deepcopy(original_tables)
expected_tables[3]=[[c.text for c in row.cells] for row in previous_table.rows]
assert [[[c.text for c in row.cells] for row in t.rows] for t in d.tables]==expected_tables
d.save(OUTPUT)
assert sha256(SOURCE.read_bytes()).hexdigest()==source_hash

ns={'w':'http://schemas.openxmlformats.org/wordprocessingml/2006/main','wp':'http://schemas.openxmlformats.org/drawingml/2006/wordprocessingDrawing'}
with ZipFile(OUTPUT) as z:
    tree=etree.fromstring(z.read('word/document.xml'))
    prose=''.join(tree.xpath('//w:t/text()',namespaces=ns))
    assert '遮断回路' not in prose
    assert not tree.xpath('//w:color[@w:val!="000000"]',namespaces=ns)
    assert '状態' not in ''.join(c.text for row in d.tables[3].rows for c in row.cells)
    assert not any('遮断回路' in v for v in tree.xpath('//wp:docPr/@descr',namespaces=ns))

(QA/'change_report.json').write_text(json.dumps({
    'source':str(SOURCE),'source_sha256':source_hash,'source_unchanged':True,
    'pin_table_restored_from':str(PRIOR),
    'pin_table_columns':['信号名','GPIO','接続先'],
    'motor_shape':'rectangle',
    'power':'MG5 standard: 24V battery, emergency stop switch, power switching board, MD10C VM+; supply negative to VM-',
    'removed':'nonexistent emergency stop power interruption circuit and prose',
    'other_paragraphs_and_tables_preserved':True,
    'output':str(OUTPUT),
},ensure_ascii=False,indent=2),encoding='utf-8')
print(OUTPUT)
