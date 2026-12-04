from pathlib import Path
import math
from PIL import Image, ImageDraw, ImageFont
from docx import Document
from docx.shared import Mm, Pt, RGBColor
from docx.enum.text import WD_ALIGN_PARAGRAPH
from docx.enum.table import WD_TABLE_ALIGNMENT, WD_CELL_VERTICAL_ALIGNMENT
from docx.oxml import OxmlElement
from docx.oxml.ns import qn

ROOT = Path(__file__).resolve().parent
ASSETS = ROOT / 'qa'
ASSETS.mkdir(exist_ok=True)
FONT = r'C:\Windows\Fonts\YuGothM.ttc'
FONT_B = r'C:\Windows\Fonts\YuGothB.ttc'
INK = '#172334'
BLUE = '#264861'
PALE = '#edf3f7'
GRAY = '#d9d9d9'

def f(size, bold=False):
    return ImageFont.truetype(FONT_B if bold else FONT, size)

def center(draw, box, text, size=30, bold=False, fill=INK):
    x1,y1,x2,y2=box
    font=f(size,bold)
    b=draw.multiline_textbbox((0,0),text,font=font,spacing=12,align='center')
    draw.multiline_text(((x1+x2-(b[2]-b[0]))/2,(y1+y2-(b[3]-b[1]))/2-b[1]),text,font=font,spacing=12,align='center',fill=fill)

def box(draw, rect, text, size=29, fill=PALE):
    draw.rounded_rectangle(rect, radius=12, fill=fill, outline=BLUE, width=3)
    center(draw,rect,text,size,True)

def arrow(draw, start, end, fill=BLUE, width=5):
    draw.line((start,end),fill=fill,width=width)
    a=math.atan2(end[1]-start[1],end[0]-start[0])
    pts=[end,(end[0]-18*math.cos(a-.5),end[1]-18*math.sin(a-.5)),(end[0]-18*math.cos(a+.5),end[1]-18*math.sin(a+.5))]
    draw.polygon(pts,fill=fill)

def diagrams():
    im=Image.new('RGB',(1600,680),'white'); d=ImageDraw.Draw(im)
    box(d,(35,135,365,320),'PC 操作画面\n地図と状態の表示\n目的地の選択',30)
    box(d,(560,100,1080,365),'Raspberry Pi\nROS 2\n地図作成と自己位置推定\n経路計画 走行制御 停止保護',30)
    box(d,(1260,135,1570,320),'ESP32\n安全側の指令を受信\nモーター出力制御',29)
    box(d,(35,470,365,625),'RPLIDAR S1\n周囲の距離を計測',30)
    box(d,(1260,470,1570,625),'左右モーター\nクローラー駆動',30)
    arrow(d,(365,185),(560,185)); center(d,(370,110,550,170),'目的地と操作',23)
    arrow(d,(560,280),(365,280)); center(d,(370,230,550,270),'地図と状態',23)
    arrow(d,(1080,220),(1260,220)); center(d,(1080,140,1260,205),'停止保護後\nの速度指令',23)
    arrow(d,(1410,320),(1410,470)); center(d,(1425,350,1580,435),'PWMと方向',23)
    d.line([(365,545),(470,545),(470,330)],fill=BLUE,width=5); arrow(d,(470,330),(560,330))
    center(d,(480,415,760,485),'点群を自己部材除外後に利用',23)
    center(d,(580,510,1150,615),'現在はエンコーダーを使用しない暫定構成\n人物認識やアンケートは到着後の別機能',26)
    im.save(ASSETS/'architecture.png')

    im=Image.new('RGB',(1600,420),'white');d=ImageDraw.Draw(im)
    labels=['待機','目的地選択\n経路確認','開始受付\n接続確認','向き合わせ\n前進','到着\n停止']
    for i,lab in enumerate(labels):
        x=20+i*320;box(d,(x,35,x+270,170),lab,29)
        if i<4:arrow(d,(x+270,102),(x+320,102))
    d.line([(795,170),(795,230)],fill=BLUE,width=4)
    d.line([(1115,170),(1115,230)],fill=BLUE,width=4)
    d.line([(795,230),(1115,230)],fill=BLUE,width=4)
    arrow(d,(955,230),(955,285))
    box(d,(595,285,1315,390),'手動停止 通信断 センサー異常 時間超過 → 中止',26,fill='#f1f1f1')
    center(d,(20,265,555,395),'障害物待ちや経路待ち中は出力ゼロ\n異常終了後は目的地を指定し直す',25)
    im.save(ASSETS/'flow.png')

    im=Image.new('RGB',(1600,810),'white');d=ImageDraw.Draw(im)
    d.rectangle((20,20,1580,785),outline=BLUE,width=3)
    d.rectangle((20,20,1580,100),fill=PALE)
    d.text((45,39),'自律移動画面の構成例',font=f(33,True),fill=INK)
    d.text((860,44),'接続状態  地図  点群  停止保護',font=f(27),fill=INK)
    d.rectangle((50,135,1000,680),fill='#fafafa',outline=GRAY,width=2)
    for x in range(80,1000,65):d.line((x,135,x,680),fill='#e8e8e8')
    for y in range(155,680,65):d.line((50,y,1000,y),fill='#e8e8e8')
    d.line([(160,600),(160,225),(860,225)],fill='#6c747c',width=14)
    d.line([(290,550),(540,445),(775,350)],fill='#347b63',width=7)
    d.ellipse((255,515,325,585),fill='#264861')
    d.polygon([(290,500),(273,535),(308,535)],fill='#264861')
    d.ellipse((758,330,792,364),fill='#a45634')
    d.text((330,550),'現在位置と向き',font=f(25),fill=INK)
    d.text((790,340),'目的地',font=f(25),fill=INK)
    d.text((470,440),'計画経路',font=f(25),fill=INK)
    for a in range(0,330,15):
        x=290+125*math.cos(math.radians(a)); y=550+125*math.sin(math.radians(a))
        d.ellipse((x-3,y-3,x+3,y+3),fill='#4078a0')
    d.text((1080,145),'目的地と残り距離',font=f(29,True),fill=INK)
    d.text((1080,205),'X 座標   Y 座標',font=f(26),fill=INK)
    box(d,(1070,265,1520,335),'経路を確認',29)
    box(d,(1070,365,1520,435),'移動開始',29)
    box(d,(1070,465,1520,555),'停止',34,fill='#f6eeec')
    d.text((1070,605),'障害物停止 ON / OFF',font=f(27,True),fill=INK)
    d.text((1070,655),'理由と更新時刻を表示',font=f(26),fill=INK)
    d.text((55,720),'状態例   待機中  /  移動中  /  障害物待ち  /  到着  /  異常停止',font=f(27),fill=INK)
    im.save(ASSETS/'ui.png')

doc=Document()
sec=doc.sections[0]
sec.page_width=Mm(210);sec.page_height=Mm(297)
sec.top_margin=Mm(18);sec.bottom_margin=Mm(17);sec.left_margin=Mm(20);sec.right_margin=Mm(20)
sec.header_distance=Mm(7);sec.footer_distance=Mm(8)
styles=doc.styles
for st in styles:
    for border in st._element.xpath('.//w:pBdr'):
        border.getparent().remove(border)
for name in ['Normal','Title','Subtitle','Heading 1','Heading 2','Heading 3','Caption']:
    st=styles[name];st.font.name='Yu Gothic';st.font.color.rgb=RGBColor(0,0,0)
    st._element.get_or_add_rPr().get_or_add_rFonts().set(qn('w:eastAsia'),'游ゴシック')
styles['Normal'].font.size=Pt(10)
styles['Normal'].paragraph_format.line_spacing=1.18
styles['Normal'].paragraph_format.space_after=Pt(6)
styles['Title'].font.size=Pt(23);styles['Title'].font.bold=True
styles['Title'].paragraph_format.space_after=Pt(7)
styles['Subtitle'].font.size=Pt(11)
styles['Subtitle'].font.italic=False
styles['Subtitle'].paragraph_format.space_after=Pt(10)
for name,size in [('Heading 1',16),('Heading 2',11.5),('Heading 3',10.5)]:
    styles[name].font.size=Pt(size);styles[name].font.bold=True
    styles[name].paragraph_format.space_before=Pt(10)
    styles[name].paragraph_format.space_after=Pt(6)
styles['Caption'].font.size=Pt(9)
styles['Caption'].paragraph_format.space_after=Pt(7)
doc.core_properties.title='MIRS2601 自律移動MVP設計書'
doc.core_properties.subject='HTML掲載用原稿と自律移動機能の設計'
doc.core_properties.author='MIRS2601'
doc.core_properties.keywords='MIRS2601 自律移動 MVP LiDAR SLAM'

def p(text,bold=False,style=None):
    q=doc.add_paragraph(style=style)
    r=q.add_run(text);r.bold=bold
    return q
def h(text,level=1):return doc.add_paragraph(text,style=f'Heading {level}')
def bullet(text):
    q=p('・'+text)
    q.paragraph_format.left_indent=Mm(2)
    q.paragraph_format.first_line_indent=Mm(-2)
    return q
def table(headers,rows,widths,font=9):
    t=doc.add_table(rows=1,cols=len(headers));t.alignment=WD_TABLE_ALIGNMENT.CENTER;t.autofit=False
    pr=t._tbl.tblPr
    borders=OxmlElement('w:tblBorders')
    for edge in ['top','left','bottom','right','insideH','insideV']:
        e=OxmlElement('w:'+edge);e.set(qn('w:val'),'single');e.set(qn('w:sz'),'5');e.set(qn('w:color'),'D9D9D9');borders.append(e)
    pr.append(borders)
    for i,w in enumerate(widths):t.columns[i].width=Mm(w)
    for ri,values in enumerate([headers]+rows):
        cells=t.rows[0].cells if ri==0 else t.add_row().cells
        trpr=t.rows[ri]._tr.get_or_add_trPr()
        no=OxmlElement('w:cantSplit');trpr.append(no)
        if ri==0:rep=OxmlElement('w:tblHeader');trpr.append(rep)
        for i,(cell,value) in enumerate(zip(cells,values)):
            cell.width=Mm(widths[i]);cell.vertical_alignment=WD_CELL_VERTICAL_ALIGNMENT.CENTER
            tcpr=cell._tc.get_or_add_tcPr()
            mar=OxmlElement('w:tcMar')
            for side,val in [('top',75),('bottom',75),('left',95),('right',95)]:
                e=OxmlElement('w:'+side);e.set(qn('w:w'),str(val));e.set(qn('w:type'),'dxa');mar.append(e)
            tcpr.append(mar)
            sh=OxmlElement('w:shd');sh.set(qn('w:fill'),'E5EDF3' if ri==0 else ('F5F8FA' if ri%2==0 else 'FFFFFF'));tcpr.append(sh)
            q=cell.paragraphs[0];q.paragraph_format.space_after=Pt(0);q.paragraph_format.line_spacing=1.1
            if i==0 and widths[i]<=24:q.alignment=WD_ALIGN_PARAGRAPH.CENTER
            r=q.add_run(str(value));r.font.size=Pt(font);r.bold=ri==0
    doc.add_paragraph().paragraph_format.space_after=Pt(0)
    return t
def pic(name,caption,width=170):
    q=doc.add_paragraph();q.paragraph_format.space_after=Pt(2);q.alignment=WD_ALIGN_PARAGRAPH.CENTER
    r=q.add_run();r.add_picture(str(ASSETS/name),width=Mm(width))
    # Native alternative text for screen readers.
    for dp in q._p.xpath('.//wp:docPr'):dp.set('descr',caption)
    p(caption,style='Caption')
def page():doc.add_page_break()

footer=sec.footer.paragraphs[0];footer.alignment=WD_ALIGN_PARAGRAPH.RIGHT
r=footer.add_run('MIRS2601  自律移動MVP  |  ');r.font.size=Pt(8)
fld=OxmlElement('w:fldSimple');fld.set(qn('w:instr'),'PAGE');footer._p.append(fld)

diagrams()

# Page 1
p('MIRS2601\n自律移動MVP設計書',style='Title')
p('HTML掲載用原稿  自律移動機能の設計と評価計画',style='Subtitle')
p('文書番号案  MIRS2601-PLAN-AUTONOMY-001　　基準日  2026年10月31日')
table(['版数','更新日','作成区分','承認','改訂内容'],[['A01','2026.10.31','自律移動担当用','未承認','初版 自律移動に範囲を限定']],[15,28,37,20,70],8.5)
p('本書は、MIRS2601の自律移動機能を実装・評価するためのMVP設計書である。地図上の目的地を指定し、LiDARによる位置推定を使って移動し、到着または異常時に停止する機能を対象とする。各節の本文・表・図は、HTML制作担当者が設計書ページへ掲載する内容として使用する。')
h('1 MVP仕様概要')
h('利用者とユースケース',2)
p('利用者は、屋内で機体を運用・評価するMIRS2601のメンバーである。操作者が地図と周囲を確認し、目的地を指定して開始する。機体は自律的に向きを合わせて前進し、到着後に停止する。対話やアンケートなどの後続機能へは、到着と停止指令を確認してから引き継ぐ。')
h('MVPに含める範囲',2)
bullet('地図と点群の表示、自己位置推定、目的地の指定、経路確認、明示操作による開始。')
bullet('短距離の目的地移動、障害物停止ONでの停止・待機、通信・センサー異常時の中止、ログ保存。')
bullet('後退は使用しない。人物の自動選択・人物追従・巡回・表情認識・アンケート・ゲームは本書の実装対象に含めない。')
h('完了を判断する中心指標',2)
table(['項目','MVPの評価目標'],[
 ['短距離移動','0.3〜1.0mの指定地点へ移動し、停止までを確認する。'],
 ['再現性','直進と向き合わせを含む条件で、それぞれ3回連続成功を目標とする。'],
 ['停止と保護','手動停止、通信断、点群異常、進捗なしで停止し、異常後に自動再開しない。']
],[31,139],9)
p('上記の評価目標は本書で設定する設計提案であり、達成済みの成績ではない。現在はエンコーダー不使用・障害物停止OFFの暫定運用記録があるため、そのまま障害物回避を含むMVP完成とは判定しない。［S2 S3 S5］')

# Page 2
page();h('2 システム構成図')
p('自律移動の判断はRaspberry Pi、モーター出力はESP32、操作と可視化はPCのWeb画面が担当する。LiDAR点群を地図作成・位置推定・障害物判定へ利用する。走行指令は独立した停止保護を経由してESP32へ送る。')
pic('architecture.png','図1 自律移動を構成する機器とデータの流れ')
p('現在はエンコーダー配線の不具合に伴い、速度フィードバックを使わない暫定方式である。LiDAR SLAMで位置を推定するが、指令したm/sやrad/sが実速度と一致する保証はない。エンコーダー復帰は配線・信号の確認とPi／ESP32両側の設定整合を伴う別工程とする。［S2］')
h('3 モジュール分担')
table(['担当領域','主な作業','受け渡す内容'],[
 ['メカ','直径750mmの円形外形、フレーム、クローラー、センサー固定を確認する。','寸法、LiDAR位置、支柱・ケーブルの位置。'],
 ['電装','電源、非常停止、モーター配線、ESP32とドライバーの接続を確認する。','停止時出力、左右の動作方向、配線の状態。'],
 ['自律移動ソフト','点群処理、SLAM、目的地移動、停止保護、診断ログを担当する。','動作状態、経路、停止理由、到着結果。'],
 ['HTML制作','本書の章・表・図を設計書ページに掲載する。','見出し、図の凡例、現在値と評価目標の区別。'],
 ['評価担当','準備確認、試験操作、距離と停止結果の記録を担当する。','試験条件、ログ、目視結果、合否。']
],[29,78,63],9)
p('各担当者の氏名と実施日は、チーム内の分担確定時に記入する。Jetson AGX Orinやカメラによる人物認識は関連する別機能として扱い、本図では走行の必須機器に含めない。［S1 S2 S6］')

# Page 3
page();h('4 機能詳細設計')
h('4 1 地図作成と自己位置推定',2)
p('RPLIDAR S1の点群から、支柱など既知の自己部材に対応する実測点を除外し、SLAMで地図と現在位置・向きを推定する。地図・点群・機体・経路・目的地の座標関係を統一し、表示を回転させても保存地図や走行用座標は変更しない。［S2 S7］')
p('直近記録の点群は約10Hz、SLAMの位置更新は静止時約0.2秒間隔。常時保証値ではなく、処理設定変更後の旋回追従は追加評価が必要である。［S1］')
h('4 2 目的地設定と経路計画',2)
p('地図クリックまたはX／Y入力で目的地を選び、経路を確認する。この時点では走行しない。開始時に地図・姿勢・点群・停止保護・ESP32通信と設定整合を再確認し、再計画する。')
p('障害物停止ONでは、直線で到達可能なら直行し、必要に応じて地図と実点群を用いて迂回する。未知領域を空きの証拠にはせず、進行可能な範囲を点群で確認する。OFF時は地図・点群の表示を保ったまま障害物回避を省略する。［S2 S4］')
h('4 3 走行制御と到着判定',2)
p('目的地方向との差が0.25radより大きい場合は前進せず、その場で向きを合わせる。方向が合ったら前進し、進行中は位置と向きを更新して追従する。後方の目的地へも、後退せず旋回後に前進する。1m以内の目標では、SLAM上の残距離5cm以内を到着条件とする。到着時の最終方位の指定は対象外とする。［S4］')
pic('flow.png','図2 目的地指定から到着と中止までの基本フロー',155)
h('4 4 現在の暫定運用における制限',2)
table(['項目','確認記録時の設定','読み方'],[
 ['目的地と経路','目的地1m以内 経路長5m以内','エンコーダー不使用モードの上限。'],
 ['実行と進捗','1回20秒 進捗なし8秒で中止','経路待ち・障害物待ちも無制限には続けない。'],
 ['直進と旋回','直進指令0.20〜0.30m/s\nその場旋回 下限と上限0.50rad/s','評価前に実行値を再確認する。実速度の保証ではない。［S3 S4 S5］']
],[31,70,69],9)

# Page 4
page();h('5 安全設計')
h('5 1 障害物停止と異常停止の区別',2)
p('障害物停止ONでは、LiDAR中心から全方向半径0.50m以内の実測物体を停止対象とする。機体の円形外形は半径0.375mであり、0.50mは外周から50cmの距離を意味しない。移動中の掃引外形も確認する。障害物待ちでは出力をゼロにし、同じ移動が有効で、空きと他の条件を再確認できた場合に再開する。［S2 S4］')
p('障害物停止OFFは、近接停止と経路上の障害物回避をともに省略する試験用の動作である。点群・位置・通信の正常性確認、手動停止、後退禁止、時間制限は継続する。画面にはOFF状態を常時明記する。MVPの障害物対応はONに戻した状態で評価する。［S2 S5］')
table(['検出する条件','処理と復帰条件'],[
 ['手動停止','実行中の移動を取り消し、出力ゼロ。再開には目的地の再指定と開始を行う。'],
 ['画面の接続断','初回接続確認待ちは最大10秒、開始後の接続確認途絶は2秒で中止する。'],
 ['点群やESP32診断の途絶','0.5秒を超える鮮度不足などで中止する。受信していても有効点不足なら停止する。'],
 ['位置情報の不整合','スキャンと同時刻の位置を使う。短い変換待ち中はゼロ、最大0.5秒を超えれば中止する。'],
 ['進捗なしと実行時間超過','現在モードでは8秒／20秒で中止。位置変化4cm超または向き変化0.08rad超を進捗とする。'],
 ['設定不一致と走行競合','PiとESP32のエンコーダーモード、ナビと停止保護の設定ID、指令経路を照合して拒否する。'],
 ['異常停止の保持','原因解消後に解除する。解除に失敗したら条件を再確認し、解除成功だけで走行を再開しない。'],
 ['ESP32側の通信途絶','既存ファームの受信途絶300msの停止処理を維持する。']
],[45,125],9)
h('5 2 自己部材の除外と後退禁止',2)
p('四隅の20mm角支柱4本は、LiDARから前後・左右各0.25mの配置を基準とし、外接円と15mmの許容を使って除外する。後方ケーブルはLiDARから後ろ20〜45cm、左右各25cmの範囲にある実測点を除外する。除外した点や物陰を、障害物がない証拠として扱わない。［S2］')
p('後方の検知制約とケーブルのため、後退は禁止する。部材位置が変わった場合は寸法と除外設定を再確認し、残る反応を消す目的で無制限に除外範囲を広げない。物理非常停止の確認はソフト停止とは別に行う。')

# Page 5
page();h('6 使用部品一覧')
p('自律移動に必要な既存機材を示す。数量は構成上の必要数であり、在庫・購入実績・価格を示すものではない。型番が確定していない機材は、実機台帳で補完する。')
table(['部品名','用途','型番と仕様','必要数','単価'],[
 ['メイン計算機','SLAM 経路計画 停止保護','Raspberry Pi\n詳細型番は要確認','1','要確認'],
 ['周囲認識センサー','点群 地図 距離計測','RPLIDAR S1','1','要確認'],
 ['モーター制御基板','受信指令の出力制御','ESP32\n搭載基板の型番は要確認','1','要確認'],
 ['モータードライバー','左右モーターの駆動','MD10C R3','2','要確認'],
 ['クローラー駆動部','左右差動による移動','モーターとクローラー\n詳細仕様は要確認','左右1組','要確認'],
 ['電源と非常停止','計算機 センサー 駆動系の給電と停止','容量 配線 遮断対象を実機で確認','一式','要確認'],
 ['操作用PC','地図表示と目的地操作','Webブラウザー\nPCとPiの接続環境','1','要確認']
],[34,40,58,20,18],8.5)
p('機体の完成形は直径750mmのアクリル板、500mm角フレーム、20mm角支柱4本。LiDARはフレーム中心に配置する。エンコーダーは修理と動作確認後の復帰対象であり、現在の位置推定には使用していない。［S1 S2］')
h('7 通信仕様')
p('PCから目的地と操作指示をPiへ送り、Piは地図・点群・動作状態を返す。Pi内部ではROS 2、ESP32との接続には既存のmicro-ROS経路を利用する。')
table(['区間','内容','方式と条件'],[
 ['PC と Pi','地図 点群 状態 目的地 開始 停止 接続確認','SSH転送を介したローカルHTTP。地図画面はPCの127.0.0.1:8766。'],
 ['Pi 内部','点群 地図 姿勢 走行指令 停止理由','ROS 2 Jazzy。目的地移動APIは127.0.0.1:8767。'],
 ['Pi と ESP32','停止保護後の速度指令 診断','既存のmicro-ROS経路。／cmd_vel → 停止保護 → ／cmd_vel_safe → ESP32。'],
 ['表示と監視','更新時刻 鮮度 エラー情報','画面の表示停止とPi側の点群停止を分けて診断する。']
],[28,60,82],8.5)
p('プレビュー・開始・停止・接続確認は既存のpreview／start／stop／heartbeatを利用する。HTML設計書ページは説明資料であり、掲載した操作例から実機へ指令を送る機能は必要としない。［S2 S4］')

# Page 6
page();h('8 UIと操作フロー')
p('操作者はPCの既存地図画面を使う。下図は表示項目を説明する模式図であり、実機のスクリーンショットや操作可能な画面ではない。HTML掲載時もこの区別を明記する。')
pic('ui.png','図3 既存操作画面で必要な情報と操作の模式図')
table(['順序','操作','機体と画面の応答'],[
 ['1','接続して状態を確認','地図・点群・現在位置の更新と停止状態を確認する。'],
 ['2','目的地を指定','ピンまたは座標で指定し、経路と移動範囲を確認する。機体は動かない。'],
 ['3','移動開始','開始条件を再検査し、接続確認後に向き合わせ・前進する。'],
 ['4','移動状況を監視','残距離、待機理由、障害物停止ON／OFF、データの更新状態を確認する。'],
 ['5','到着または中止','到着で停止。異常・中止後は古い目的地を自動再開しない。']
],[14,46,110],9)
h('表示文言と操作上の条件',2)
bullet('状態は「待機中」「経路確認済み」「移動中」「障害物待ち」「到着」「異常停止」を文字で示す。色だけで区別しない。')
bullet('プレビューは30秒で失効する。選択後に機体が15cmまたは0.2radを超えて変わった場合は選び直す。移動中の目的地変更は、停止後に行う。')
bullet('停止操作は見つけやすい位置に置き、通信が切れた表示を到着表示へ置き換えない。「障害物停止OFF」と「LiDAR正常」は別の情報として示す。［S4 S5］')

# Page 7
page();h('9 テスト計画とKPI評価')
p('以下はMVPの受入評価案である。実機・地図・配線・停止手段を確認し、障害物対応の試験は停止ONで実施する。試験ごとに設定値、目標、開始／終了姿勢、実測距離、停止理由、ログを残す。実機評価は担当者の立会いで実施する。')
table(['試験','条件と方法','合格基準'],[
 ['T01 表示と準備','静止状態で地図 点群 現在位置を60秒観測する。','各データの時刻が進む。準備不足では開始を拒否する。'],
 ['T02 プレビュー','目的地を指定し、経路確認までで止める。','経路が表示される。走行指令とモーター出力はゼロ。'],
 ['T03 短距離直進','0.3m 0.5m 1.0mの目標を条件に分け、各3回試す。','各条件で3回連続到着。SLAM上5cm以内、床上実測10cm以内を評価目標とする。'],
 ['T04 向き合わせ','左右の向き合わせを必要とする目標で各3回試す。','後退せず到達し、停止する。片側の不動や地図ずれで到着を誤判定しない。'],
 ['T05 障害物対応','停止ONで停止範囲への物体進入を模擬し、空きを再確認する。','ゼロ出力と停止を確認。同一実行の有効期間内だけ再開し、衝突しない。'],
 ['T06 中止と異常','手動停止、画面接続断、点群途絶、設定不一致を個別に試す。','規定条件でゼロ出力または開始拒否。異常後は自動再開しない。'],
 ['T07 進捗と時間','模擬環境で進捗なし8秒、実行20秒、後退指令を確認する。','上限で中止。待機や再探索で時計を延長せず、後退指令を拒否する。'],
 ['T08 後続連携','到着と停止指令確認を模擬し、次処理への遷移を確認する。','到着成功時だけ次処理へ渡す。移動失敗・中止では開始しない。']
],[28,71,71],8.5)
h('停止時間と精度の評価方法',2)
p('通信断2秒や鮮度0.5秒はソフトの判定条件であり、実機の制動距離や完全静止までの時間とは異なる。異常発生時刻、ゼロ指令時刻、目視での停止時刻を分けて記録する。SLAM上の到着判定と床上の実測誤差も別々に記録する。')
h('これまでに確認された範囲',2)
p('10月23日には、支柱を取り外した状態で指定地点へ移動できたという利用者報告がある。一方、一時停止が残った。その後に円形外形、後退禁止、エンコーダー不使用などへ構成が変わっているため、この実績を現在構成の合格結果には流用しない。［S7］')
p('10月30日の旋回下限追加は制御試験14項目と停止出力確認が完了したが、変更後の実旋回は未確認である。スキャン不足による異常停止の解除成功も確認されたが、安定走行の合格を示すものではない。［S1 S3 S5］')

# Page 8
page();h('10 スケジュールとマイルストーン')
p('開始日・担当者はチーム内で確定する。新規に全機能を作る工程ではなく、既存実装を現在構成で再評価する順序を示す。日付を伴う確約や完了済みの予定ではない。')
table(['段階','作業','完了条件'],[
 ['M1 現状固定','配線 部材位置 点群 設定値 停止状態を確認する。','構成と実行中設定を記録し、左右駆動とセンサーを評価できる。'],
 ['M2 短距離成立','直進と左右の向き合わせを評価する。','T02〜T04の結果と実測誤差を記録する。'],
 ['M3 保護評価','停止ONと通信・点群異常を評価する。','T05〜T07の停止と復帰条件を満たす。'],
 ['M4 連携と公開原稿','到着後の受け渡しとHTML掲載内容を確認する。','T08を確認し、確認済み結果だけをHTMLの実績へ反映する。']
],[30,73,67],9)
h('11 想定される課題と対策')
table(['課題','対策と評価上の注意'],[
 ['旋回で点群と地図がずれる','SLAM処理間隔の改善後、実機の旋回追従を再評価する。速い旋回の成立を指令値だけで判断しない。'],
 ['旋回終盤で動かない','その場旋回の下限指令を評価する。下限は暫定値であり、実速度・始動出力を測って調整する。'],
 ['左右の動作がばらつく','端子接触不良についてはケーブル作り直しと回転確認の利用者報告がある。負荷下で左右の再現性を別途確認する。'],
 ['USBと表示接続の途絶','Piの生点群、処理後点群、地図配信、PC中継を順に切り分ける。Wi-Fi／SSH停止とLiDAR停止を混同しない。'],
 ['自己部材による点群の欠け','支柱とケーブルを限定して除外し、除外前後の正常性を確認する。欠けを空きとして扱わない。'],
 ['エンコーダー不使用','短距離・短時間の暫定制限を維持する。復帰後は信号方向と停止時ノイズ、Pi／ESP32整合を確認する。']
],[43,127],9)
p('直近には「障害物停止OFF／LiDARのスキャンが正常に取得できません」の再発報告があり、点群正常性の切り分けが進められている。受信の有無だけで正常と扱わず、有効な点群と位置推定を確認することを優先する。［S1］')

# Page 9
page();h('付録 HTML掲載時の整理と参照情報')
h('掲載内容の扱い',2)
p('本文の1〜11節を設計書ページの基本構成とし、図1をシステム構成図、図2を機能フロー、図3をUI説明図として使用する。図はWord内から取り出せる画像として埋め込んでいる。')
bullet('「MVPの評価目標」「現在の暫定設定」「過去に確認された実績」を別の情報として掲載する。')
bullet('25m・120秒・後退50cmなどの旧条件を、現在の設定に混在させない。部品価格、担当者名、期日はチームで確定後に補う。')
bullet('HTML化は文書掲載を目的とし、実機操作機能の新規開発や既存走行ソフトの変更を伴わない。')
h('参照資料',2)
p('下表の会話タイトル・ファイル名は、仕様の出典を確認するための参照先である。基準日は2026年10月31日とし、進行中の調査は完了実績に含めない。ローカル資料はプロジェクト内outputsを基準とする。')
table(['ID','参照先','反映した内容'],[
 ['S0','20251020_MVPdesign_sample.pdf','MVP設計書の章構成と掲載項目。'],
 ['S1','会話 10/25-\n10月30日までの完了内容と直近報告','端子不良の利用者報告、旋回確認、SLAM更新改善、LiDAR異常の再発。'],
 ['S2','HANDOFF-20261027.md\nHANDOFF-20261029.md','円形外形、自己部材除外、後退禁止、エンコーダー不使用、停止ON／OFF、起動復旧。'],
 ['S3','turn-final-output-20261030/README.md','その場旋回の下限、方向誤差の閾値、変更直後の試験範囲。'],
 ['S4','turn-final-output-20261030/candidate/tools/\npin_navigation.py\nnavigation_policy.py\nrobot_geometry.py','開始条件、到着条件、現在モードの制限、指令経路と外形。'],
 ['S5','release-result-20261030.md','スキャン不足での停止保持、解除成功、後続の速度・旋回設定。'],
 ['S6','HANDOFF-interaction.md','到着後の対話・アンケート・ゲームとの機能境界。'],
 ['S7','会話 10/11-10/23\n会話 先生への作業報告を作成\nMIRS-navigation-spec-20261016.md','指定地点移動の報告、旧条件と現在条件の区別、表示座標の方針。']
],[12,88,70],8)
p('仕様の更新時は、本文の数値とHTMLの表示値を同時に見直す。実機評価記録には、障害物停止の状態、エンコーダーモード、直進・旋回の上下限、目的地・時間制限を残す。')

out=ROOT/'MIRS2601_自律移動MVP設計書.docx'
doc.save(out)
print(out)
print('paragraphs',len(doc.paragraphs),'tables',len(doc.tables),'figures',len(doc.inline_shapes))
