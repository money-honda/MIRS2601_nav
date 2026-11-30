from pathlib import Path
from zipfile import ZipFile
from io import BytesIO
from hashlib import sha256
import copy
import json
import math
from lxml import etree
from PIL import Image, ImageDraw, ImageFont, ImageChops

ROOT=Path(__file__).resolve().parent
QA=ROOT/'qa'
QA.mkdir(exist_ok=True)
SOURCE=Path(r'C:\Users\money\OneDrive\Desktop\自律移動について.docx')
OUTPUT=ROOT/'自律移動について_修正版.docx'
NS={'w':'http://schemas.openxmlformats.org/wordprocessingml/2006/main'}

replacements=[
 ('四隅の20mm角支柱は中心から4cmの範囲を除外する。',
  '四隅の20mm角支柱は、各中心から半径4cm以内（境界を含む）の測定点を除外する。'),
 ('対象が正面約1.0mで静止した状態で、人物と距離の基準を取得する。',
  '対象が正面約1.50mで静止した状態で、人物と距離の基準を取得する。'),
 ('LiDAR基準で対象の反射面まで約1.25m。',
  'LiDAR中心から対象の反射面まで約1.0m。1.0m以下で停止し、距離の追い直しはしない。'),
 ('約1.50mから接近し、実測1.25±0.10mでの停止を3回連続で達成する。衝突・後退は0件。',
  '約1.50mから接近し、約1.0mで停止する動作を3回連続で確認する。多少の前後差は許容し、衝突・後退・停止後の再接近は0件。'),
]

source_hash=sha256(SOURCE.read_bytes()).hexdigest()
with ZipFile(SOURCE) as archive:
    entries=[(item,archive.read(item.filename)) for item in archive.infolist()]
originals={item.filename:data for item,data in entries}
root=etree.fromstring(originals['word/document.xml'])
original_root=copy.deepcopy(root)

def replace_preserving_runs(paragraph,old,new):
    nodes=paragraph.xpath('.//w:t',namespaces=NS)
    text=''.join(node.text or '' for node in nodes)
    if old not in text:
        return False
    assert text.count(old)==1
    start=text.index(old);end=start+len(old)
    offset=0;inserted=False
    for node in nodes:
        value=node.text or '';left=offset;right=left+len(value);offset=right
        a=max(start,left);b=min(end,right)
        if a>=b:
            continue
        node.text=value[:a-left]+(new if not inserted else '')+value[b-left:]
        inserted=True
    assert ''.join(node.text or '' for node in nodes)==text.replace(old,new,1)
    return True

for old,new in replacements:
    count=sum(replace_preserving_runs(p,old,new) for p in root.xpath('.//w:p',namespaces=NS))
    assert count==1,(old,count)

# Keep paragraph, run, table and drawing properties exactly as supplied.
def without_text(tree):
    tree=copy.deepcopy(tree)
    for node in tree.xpath('.//w:t',namespaces=NS):
        node.text=''
    return etree.tostring(tree,method='c14n')
assert without_text(original_root)==without_text(root),'Formatting changed'

# Regenerate the existing code-drawn diagram with only the distance label changed.
def font(size,bold=False):
    return ImageFont.truetype(r'C:\Windows\Fonts\YuGothB.ttc' if bold else r'C:\Windows\Fonts\YuGothM.ttc',size)

def center(d,rect,text,size):
    x0,y0,x1,y1=rect;f=font(size,True)
    b=d.multiline_textbbox((0,0),text,font=f,spacing=12,align='center')
    d.multiline_text(((x0+x1-(b[2]-b[0]))/2,(y0+y1-(b[3]-b[1]))/2-b[1]),text,font=f,spacing=12,align='center',fill='#000000')

def box(d,rect,text,size):
    d.rounded_rectangle(rect,radius=12,fill='#f2f2f2',outline='#000000',width=3)
    center(d,rect,text,size)

def arrow(d,start,end):
    d.line((start,end),fill='#000000',width=5)
    a=math.atan2(end[1]-start[1],end[0]-start[0])
    d.polygon([end,(end[0]-18*math.cos(a-.5),end[1]-18*math.sin(a-.5)),
              (end[0]-18*math.cos(a+.5),end[1]-18*math.sin(a+.5))],fill='#000000')

im=Image.new('RGB',(1600,340),'white');d=ImageDraw.Draw(im)
labels=['待機と対象選択','距離の基準取得\n走行なし','開始要求\n向き合わせと前進','約1.0mで停止\n接近完了を通知']
for i,label in enumerate(labels):
    x=20+i*400;box(d,(x,20,x+350,130),label,29)
    if i<3:arrow(d,(x+350,75),(x+400,75))
d.line([(595,130),(595,190),(995,190),(995,130)],fill='#000000',width=4)
arrow(d,(795,190),(795,225))
box(d,(430,225,1330,320),'人物消失 センサー異常 停止要求 時間上限 → 出力ゼロで中止',26)
old_image=Image.open(BytesIO(originals['word/media/image2.png'])).convert('RGB')
bbox=ImageChops.difference(old_image,im).getbbox()
assert bbox is not None and bbox[0]>=1220 and bbox[3]<=130,('Unexpected diagram changes',bbox)
buffer=BytesIO();im.save(buffer,format='PNG');image_bytes=buffer.getvalue()
(QA/'updated_state_diagram.png').write_bytes(image_bytes)

changes={
    'word/document.xml':etree.tostring(root,encoding='UTF-8',xml_declaration=True,standalone=True),
    'word/media/image2.png':image_bytes,
}
with ZipFile(OUTPUT,'w') as archive:
    for item,data in entries:
        archive.writestr(item,changes.get(item.filename,data))

with ZipFile(OUTPUT) as archive:
    changed=[name for name,old in originals.items() if archive.read(name)!=old]
assert set(changed)==set(changes)
assert sha256(SOURCE.read_bytes()).hexdigest()==source_hash,'Source was modified'
all_text=''.join(root.xpath('.//w:t/text()',namespaces=NS))
assert '1.25' not in all_text
assert 'PIN_BATT' not in all_text
(QA/'change_report.json').write_text(json.dumps({
    'source_sha256':source_hash,'changed_parts':changed,'diagram_difference_bbox':bbox,
    'replacements':[{'old':a,'new':b} for a,b in replacements],
    'formatting_preserved':True,'source_unchanged':True,
},ensure_ascii=False,indent=2),encoding='utf-8')
print(OUTPUT)
print('Text changes:',len(replacements),'Changed package parts:',changed)
