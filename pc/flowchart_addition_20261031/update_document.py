from pathlib import Path
from hashlib import sha256
from zipfile import ZipFile
from docx import Document
from docx.shared import Mm, Pt, RGBColor
from docx.enum.text import WD_ALIGN_PARAGRAPH
from docx.oxml import OxmlElement
from docx.oxml.ns import qn
from lxml import etree
import json

ROOT=Path(__file__).resolve().parent
SOURCE=ROOT/'qa'/'input.docx'
OUTPUT=ROOT/'自律移動について_フロー回路図追加版.docx'
ASSETS=ROOT/'assets'
source_hash=sha256(SOURCE.read_bytes()).hexdigest()
doc=Document(SOURCE)
original_paragraphs=[p.text for p in doc.paragraphs]
original_tables=[[[c.text for c in r.cells] for r in t.rows] for t in doc.tables]

# Replace only the old overview diagram and caption; keep user-edited prose intact.
shape=doc.inline_shapes[1]
rid=shape._inline.graphic.graphicData.pic.blipFill.blip.embed
doc.part.related_parts[rid]._blob=(ASSETS/'flowchart.png').read_bytes()
shape.width=Mm(165)
shape.height=Mm(198)
shape._inline.graphic.graphicData.pic.spPr.xfrm.ext.cx=Mm(165)
shape._inline.graphic.graphicData.pic.spPr.xfrm.ext.cy=Mm(198)
shape._inline.docPr.set('descr','人物と距離の確認、開始要求、正常性、停止要求、停止距離、向きの順に判断し、短い旋回または前進後に再判定するフローチャート。異常時と接近完了時は出力をゼロにする。')
picture_p=doc.paragraphs[29]
picture_p.alignment=WD_ALIGN_PARAGRAPH.CENTER
picture_p.paragraph_format.keep_with_next=True
picture_p.paragraph_format.space_before=Pt(0)
picture_p.paragraph_format.space_after=Pt(3)
picture_p.paragraph_format.line_spacing=1
caption=doc.paragraphs[30]
caption.text='図2 人物認識から接近と停止までのフローチャート'
doc.paragraphs[32].paragraph_format.page_break_before=True

def paragraph(text,style='Normal',before=None,after=None,size=None):
    p=doc.add_paragraph(text,style)
    if before is not None:p.paragraph_format.space_before=Pt(before)
    if after is not None:p.paragraph_format.space_after=Pt(after)
    for r in p.runs:
        r.font.color.rgb=RGBColor(0,0,0)
        if size:r.font.size=Pt(size)
    return p

def heading(text):
    p=paragraph(text,'Heading 1')
    p.paragraph_format.page_break_before=True
    return p

def picture(name,caption,alt,width=165):
    p=doc.add_paragraph()
    p.alignment=WD_ALIGN_PARAGRAPH.CENTER
    p.paragraph_format.keep_with_next=True
    p.paragraph_format.space_before=Pt(3)
    p.paragraph_format.space_after=Pt(3)
    p.paragraph_format.line_spacing=1
    shape=p.add_run().add_picture(str(ASSETS/name),width=Mm(width))
    shape._inline.docPr.set('descr',alt)
    p=paragraph(caption,'Caption',after=6)
    p.paragraph_format.keep_with_next=True

def hyperlink(p,label,url,size=8.5):
    rid=p.part.relate_to(url,'http://schemas.openxmlformats.org/officeDocument/2006/relationships/hyperlink',is_external=True)
    h=OxmlElement('w:hyperlink');h.set(qn('r:id'),rid)
    r=OxmlElement('w:r');rpr=OxmlElement('w:rPr')
    fonts=OxmlElement('w:rFonts');fonts.set(qn('w:ascii'),'Yu Gothic');fonts.set(qn('w:eastAsia'),'游ゴシック');rpr.append(fonts)
    color=OxmlElement('w:color');color.set(qn('w:val'),'000000');rpr.append(color)
    sz=OxmlElement('w:sz');sz.set(qn('w:val'),str(round(size*2)));rpr.append(sz)
    u=OxmlElement('w:u');u.set(qn('w:val'),'single');rpr.append(u)
    r.append(rpr);t=OxmlElement('w:t');t.text=label;r.append(t);h.append(r);p._p.append(h)

heading('9 ESP32とモータードライバーの回路')
paragraph('左右のMD10C R3は、それぞれPWMとDIRの2信号で制御する。図中の+VM同士、GND同士をそれぞれ接続する。ESP32・エンコーダー・各ドライバーのGNDは共通とする。',after=5)
picture('motor_circuit.png','図3 モータードライバーとモーターの接続',
        'ESP32 GPIO26から左MD10CのPWM端子2、GPIO27からDIR端子3へ接続。右はGPIO32からPWM、GPIO33からDIR。制御GND端子1と電源マイナスは共通GND。モーター電源プラスは外部非常停止の遮断回路を通す。各ドライバーの出力AとBを対応するモーターの2端子に接続。')
paragraph('制御端子は1＝GND、2＝PWM、3＝DIR。PWMとDIRは3.3V信号で、PWMは20kHz・8bitとする。モーターの配線極性は実機の回転方向に合わせる。',after=5)
paragraph('モーター用電源は各ドライバーの電源端子へ接続する。電源電圧は実機定格に合わせ、非常停止では外部回路で遮断する。モーター電流の戻り線は電源へ直接戻す。',after=5)
p=paragraph('端子仕様　',size=8.5,after=0)
hyperlink(p,'Cytron MD10C R3 取扱説明書','https://www.robot-maker.com/shop/img/cms/348%20-%20Driver%20MD10C%20Cytron/MD10C%20Rev3-0%20Users%20Manual.pdf')

heading('10 エンコーダーの分圧回路')
paragraph('エンコーダーへ5Vを供給し、左右のA相・B相を個別に分圧してESP32へ入力する。4.7kΩを信号線に直列に入れ、その先からGPIOと8.0kΩへ分岐し、8.0kΩの反対側を共通GNDへ接続する。',after=5)
picture('encoder_circuit.png','図4 左右エンコーダーのA相とB相の接続',
        '左右エンコーダーを5Vで給電。各A相B相の出力を4.7キロオームへ直列接続し、その先をESP32入力と8.0キロオームへ分岐。8.0キロオームの他端は共通GND。左AはGPIO21、左BはGPIO23、右AはGPIO16、右BはGPIO18。')
paragraph('5V入力時の計算値は、5×8.0÷（4.7＋8.0）≒3.15V。図中の約3.15VはHigh時の目安であり、実際の電圧と波形は実測する。5V出力をGPIOへ直接接続しない。',after=5)
paragraph('現在はUSE_ENCODER_FEEDBACK＝0のため、これらの入力を速度制御には使用しない。ピン番号はhardware_config.hppに合わせる。端子の描画位置は実際のコネクタ配列を示さない。',after=0)

# The replacement caption is the sole change to the original prose.
new_paragraphs=[p.text for p in doc.paragraphs]
expected=original_paragraphs.copy()
expected[30]='図2 人物認識から接近と停止までのフローチャート'
assert new_paragraphs[:len(expected)]==expected
assert original_tables==[[[c.text for c in r.cells] for r in t.rows] for t in doc.tables]

# New runs and caption must remain black; source styles are already black.
for p in [doc.paragraphs[30]]:
    for r in p.runs:r.font.color.rgb=RGBColor(0,0,0)
doc.save(OUTPUT)
assert sha256(SOURCE.read_bytes()).hexdigest()==source_hash
with ZipFile(SOURCE) as z: original_image1=z.read('word/media/image1.png')
with ZipFile(OUTPUT) as z:
    assert z.read('word/media/image1.png')==original_image1
    tree=etree.fromstring(z.read('word/document.xml'))
    ns={'w':'http://schemas.openxmlformats.org/wordprocessingml/2006/main'}
    all_text=''.join(tree.xpath('//w:t/text()',namespaces=ns))
    assert 'PIN_BATT' not in all_text
    assert not tree.xpath('//w:color[@w:val!="000000"]',namespaces=ns)
    for part in z.namelist():
        if part.startswith('word/footer') and part.endswith('.xml'):
            ft=etree.fromstring(z.read(part))
            assert not ft.xpath('//w:t/text()',namespaces=ns)

(ROOT/'qa'/'change_report.json').write_text(json.dumps({
    'source_sha256':source_hash,
    'source_unchanged':True,
    'original_prose_preserved_except_figure2_caption':True,
    'original_tables_preserved':True,
    'original_architecture_image_preserved':True,
    'figures_added':['flowchart','motor_circuit','encoder_circuit'],
    'no_footer':True,
    'all_direct_text_colors_black':True,
    'output':str(OUTPUT),
},ensure_ascii=False,indent=2),encoding='utf-8')
print(OUTPUT)
