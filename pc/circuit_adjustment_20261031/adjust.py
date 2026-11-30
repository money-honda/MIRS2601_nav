from pathlib import Path
from zipfile import ZipFile
from hashlib import sha256
from lxml import etree
from docx import Document
import json

ROOT=Path(__file__).resolve().parent
ASSETS=ROOT/'assets';ASSETS.mkdir(exist_ok=True)
QA=ROOT/'qa';QA.mkdir(exist_ok=True)
PRIOR=ROOT.parent/'circuit_revision_20261031'
SOURCE=PRIOR/'自律移動について_回路図修正版.docx'
OUTPUT=ROOT/'自律移動について_回路図更新版.docx'
ns={'s':'http://www.w3.org/2000/svg'}
tree=etree.parse(str(PRIOR/'assets/motor_circuit.svg'))

# Delete only the power switching board's ground lead and symbol.
for points in ['920,175 920,205 920,223','894,223 946,223','903,234 937,234','912,245 928,245']:
    nodes=tree.xpath('//s:polyline[@points=$p]',namespaces=ns,p=points)
    assert len(nodes)==1,points
    nodes[0].getparent().remove(nodes[0])
for old,new in [('PWM (2)','PWM'),('DIR (3)','DIR'),('GND (1)','GND')]:
    nodes=tree.xpath('//s:tspan[text()=$v]',namespaces=ns,v=old)
    assert len(nodes)==2,(old,len(nodes))
    for node in nodes:node.text=new
tree.write(str(ASSETS/'motor_circuit.svg'),encoding='utf-8',xml_declaration=True)

# The DOCX is patched after the SVG has been rendered to a PNG.
if not (ASSETS/'motor_circuit.png').exists():
    print('SVG ready');raise SystemExit(0)

doc=Document(SOURCE)
source_hash=sha256(SOURCE.read_bytes()).hexdigest()
before_text=[p.text for p in doc.paragraphs]
before_tables=[[[c.text for c in r.cells] for r in t.rows] for t in doc.tables]
old='制御端子は1＝GND、2＝PWM、3＝DIR。'
changed=[]
for i,p in enumerate(doc.paragraphs):
    if old not in p.text:continue
    # The entire clause is contained in one source run.
    matching=[r for r in p.runs if old in r.text]
    assert len(matching)==1
    matching[0].text=matching[0].text.replace(old,'',1)
    changed.append(i)
assert len(changed)==1
shape=doc.inline_shapes[2]
rid=shape._inline.graphic.graphicData.pic.blipFill.blip.embed
doc.part.related_parts[rid]._blob=(ASSETS/'motor_circuit.png').read_bytes()
shape._inline.docPr.set('descr','ESP32 GPIO26から左MD10CのPWM、GPIO27からDIRへ接続。右はGPIO32からPWM、GPIO33からDIR。制御GNDと電源マイナスは共通GND。走行用24Vバッテリーから非常停止スイッチと電源スイッチング基板を経て各MD10Cへ給電。各ドライバーの出力AとBを、四角形で示した左右のモーターへ接続。')
expected=[p.replace(old,'',1) for p in before_text]
assert [p.text for p in doc.paragraphs]==expected
assert [[[c.text for c in r.cells] for r in t.rows] for t in doc.tables]==before_tables
doc.save(OUTPUT)
assert sha256(SOURCE.read_bytes()).hexdigest()==source_hash
with ZipFile(SOURCE) as a,ZipFile(OUTPUT) as b:
    changed_parts=[p for p in a.namelist() if a.read(p)!=b.read(p)]
    assert set(changed_parts)=={'word/document.xml','word/media/image3.png'},changed_parts
(QA/'change_report.json').write_text(json.dumps({
 'source_unchanged':True,'removed_board_ground':True,
 'removed_terminal_numbers':['PWM (2)','DIR (3)','GND (1)'],
 'changed_package_parts':changed_parts,'tables_unchanged':True,
 'changed_paragraph_indexes':changed,'output':str(OUTPUT),
},ensure_ascii=False,indent=2),encoding='utf-8')
print(OUTPUT)
