from pathlib import Path

# Load only the established document helpers, with no previous body content.
previous = Path(__file__).resolve().parent.parent / 'mvp_design_20261031' / 'build_document.py'
helpers = previous.read_text(encoding='utf-8').split('# Page 1', 1)[0].rsplit('\ndiagrams()', 1)[0]
exec(compile(helpers, str(previous), 'exec'), globals())

INK = BLUE = '#000000'
PALE = '#f2f2f2'
center.__defaults__ = (30, False, '#000000')
arrow.__defaults__ = ('#000000', 5)
box.__defaults__ = (29, '#f2f2f2')
doc.core_properties.title='MIRS2601 自律移動設計 人物認識と接近'
doc.core_properties.subject='人物認識 LiDAR点群処理 接近制御 ESP32ピン配置'
doc.core_properties.author='MIRS2601'
for s in doc.sections:
    for part in (s.header,s.footer,s.first_page_header,s.first_page_footer,s.even_page_header,s.even_page_footer):
        for q in part.paragraphs:
            for child in list(q._p):
                if child.tag != qn('w:pPr'):
                    q._p.remove(child)

def monochrome_figure():
    im=Image.new('RGB',(1600,350),'white');d=ImageDraw.Draw(im)
    box(d,(20,30,350,145),'USBカメラ\n画像と撮影時刻',30)
    box(d,(20,200,350,315),'LiDAR\n点群と測定時刻',30)
    box(d,(510,45,970,305),'Raspberry Pi\n人物認識と対象の保持\n点群処理と距離測定\n接近制御と停止保護',31)
    box(d,(1120,40,1575,150),'ESP32\nPWMと方向を出力',31)
    box(d,(1120,215,1575,325),'左右モーター\nクローラー駆動',31)
    arrow(d,(350,88),(510,88));arrow(d,(350,255),(510,255))
    arrow(d,(970,100),(1120,100));arrow(d,(1345,150),(1345,215))
    im.save(ASSETS/'concise_architecture.png')

    im=Image.new('RGB',(1600,340),'white');d=ImageDraw.Draw(im)
    labels=['待機と対象選択','距離の基準取得\n走行なし','開始要求\n向き合わせと前進','約1.25mで停止\n接近完了を通知']
    for i,label in enumerate(labels):
        x=20+i*400
        box(d,(x,20,x+350,130),label,29)
        if i<3:arrow(d,(x+350,75),(x+400,75))
    d.line([(595,130),(595,190),(995,190),(995,130)],fill='#000000',width=4)
    arrow(d,(795,190),(795,225))
    box(d,(430,225,1330,320),'人物消失 センサー異常 停止要求 時間上限 → 出力ゼロで中止',26)
    im.save(ASSETS/'concise_states.png')

monochrome_figure()

# Page 1
p('自律移動設計\n人物認識と人物への接近',style='Title')
h('1 目的と動作')
p('カメラで対象の人を認識し、LiDARでその方向の距離を測りながら接近して、手前で停止する。選択した1人を対象とし、別人への自動切替や、移動する人を追い続ける動作は行わない。')
p('地図上の任意地点への移動はデバッグ専用とする。人物への接近は、地図やSLAMの更新を待たずにカメラとLiDARの情報で制御する。')
p('初回評価は平坦な屋内で、対象の顔と上半身が映る条件とする。対象は正面約1.50mで静止し、周囲の空間と停止手段を確保する。')
h('2 構成と人物認識')
pic('concise_architecture.png','図1 人物認識からモーター出力までの構成',165)
table(['機器','役割'],[
 ['USBカメラ','EMEET SmartCam S600。1280×720で撮影し、レンズはLiDARより約25cm前に配置する。'],
 ['LiDAR','RPLIDAR S1。機体中心に配置し、対象方向の距離と周囲の反射点を取得する。'],
 ['Raspberry Pi','人物認識、点群処理、距離測定、接近・停止を判断する。'],
 ['ESP32と駆動部','停止保護後の指令を受け、左右のMD10C R3を介してモーターを駆動する。']
],[40,130],9)
h('人物認識の処理',2)
bullet('MediaPipeで人物と顔を検知し、SFaceの顔特徴を比較してP01などのIDを付ける。選択後は顔の周辺を追跡し、同一人物であることを確認する。')
bullet('本人確認は類似度0.45以上、次点との差0.08以上を基準とする。新規登録は3回、再確認は2回の整合した観測を必要とする。')
bullet('対象ID、顔の位置・向き、撮影時刻を接近処理へ渡す。本人未確認や対象消失では接近を止める。画像・顔特徴は保存せず、IDは起動中だけ保持する。')

# Page 2
page();h('3 LiDAR点群の処理')
p('生点群/scan_rawから自己部材の反射を除き、処理後点群/scanを測距と障害物判定に使う。LiDARで人物の形や脚を分類せず、カメラで選択した方向の反射点を調べる。')
table(['手順','処理内容'],[
 ['1 有効点と座標','有限かつ有効距離範囲内の点を使う。各点の角度と距離を、機体前方をX、左をYとする座標へ変換する。'],
 ['2 自己部材の除外','四隅の20mm角支柱は外接円と15mmの余裕で除外する。後方ケーブルはLiDARから後ろ20〜45cm・左右各25cmの範囲だけを除外する。'],
 ['3 元データとの照合','同時刻の生点群と処理後点群の測定条件を照合し、除外を再計算して一致を確認する。取得状態は照合済みの生点群で判断する。'],
 ['4 人物方向への対応','LiDAR点を画像の水平方向へ投影し、人物枠に対応する範囲から距離候補を選ぶ。画像と点群の時刻差は0.2秒以内とする。'],
 ['5 距離の決定','距離差0.10m超で点を分割し、3点以上・幅0.25m以内の組の中央値を使う。複数候補が曖昧な場合や、距離が急変した場合は拒否する。']
],[40,130],9)
p('除外点はNaNとし、除外した領域や物陰を空き領域として扱わない。顔の大きさの変化は距離候補を選ぶ補助に使い、停止はLiDARの実測距離で判断する。')
h('4 接近と停止')
p('対象が正面約1.50mで静止した状態で、人物と距離の基準を取得する。開始要求後、顔中心が画像中央からずれていれば短く旋回し、停止して新しい画像を待つ。方向が合ったら前進し、距離を繰り返し確認する。前進と旋回は分け、後退は行わない。')
table(['項目','設計値'],[
 ['前進指令上限','0.20m/s'],
 ['旋回指令上限','0.50rad/s'],
 ['旋回と再確認','最大0.10秒の旋回後に停止し、新しい画像で再判断する。'],
 ['停止距離','LiDAR基準で対象の反射面まで約1.25m。'],
 ['指令経路','接近処理 → /cmd_vel → 停止保護 → /cmd_vel_safe → ESP32']
],[40,130],9)
p('速度・停止距離は実機評価で調整する。現在はエンコーダー不使用のため、指令値どおりの実速度は保証しない。接近完了と中止を区別して上位機能へ通知する。')

# Page 3
page();h('5 ESP32のピン配置と駆動')
p('番号はESP32のGPIO番号。左右は、機体の後ろから前方を見た左右を示す。')
table(['信号名','GPIO','接続先','状態'],[
 ['PIN_PWM_L','26','左ドライバー PWM','使用中'],
 ['PIN_DIR_L','27','左ドライバー DIR','使用中'],
 ['PIN_PWM_R','32','右ドライバー PWM','使用中'],
 ['PIN_DIR_R','33','右ドライバー DIR','使用中'],
 ['PIN_ENC_A_L','21','左エンコーダー A相','現在は不使用'],
 ['PIN_ENC_B_L','23','左エンコーダー B相','現在は不使用'],
 ['PIN_ENC_A_R','16','右エンコーダー A相','現在は不使用'],
 ['PIN_ENC_B_R','18','右エンコーダー B相','現在は不使用']
],[43,17,65,45],9)
p('PWMは20kHz・8bit、上限100／255。ESP32は前進・旋回指令を左右のモーター指令へ変換する。現在は速度フィードバックを使わず、停止要求や300msの指令途絶で出力をゼロにする。ESP32と各ドライバーのGNDは共通とする。')
h('6 ソフトウェア構成と入出力')
table(['主なプログラム','役割'],[
 ['preview.py / bridge.py','人物認識と対象選択を行い、対象ID・顔位置・撮影時刻・本人確認状態を/person_targetへ渡す。'],
 ['scan_self_filter.py\nscan_pairing.py','自己部材を除外し、同時刻の生点群と処理後点群の対応を確認する。'],
 ['camera_lidar_navigation.py\nlocal_approach_settings.py','人物方向の距離を測り、接近と停止を判断する。速度・距離・時間の設定を管理する。'],
 ['front_obstacle_stop.py / main.cpp','Pi側で停止保護を行い、ESP32側で左右モーターへ出力する。']
],[68,102],8.5)
p('上位機能からの操作は/camera_approach/配下のpreview・start・stopとする。/camera_approach/statusへ対象ID・距離・状態・理由を返し、接近完了arrivedと中止error／timeout／cancelledを区別する。接近完了時だけ次の機能へ渡す。')

# Page 4
page();h('7 動作フローと安全条件')
pic('concise_states.png','図2 開始条件と接近完了または中止までの流れ',165)
p('確認専用モードでは走行しない。走行モードでも、対象と距離の確認後に明示的な開始要求を必要とする。異常や停止要求の後は基準の確認からやり直す。')
h('停止条件',2)
bullet('対象の消失・別ID・本人未確認、画像または点群が0.5秒を超えて古い場合は中止する。')
bullet('人物方向の距離が特定できない、急変する、元データと処理後点群が一致しない場合は中止する。')
bullet('ESP32通信・設定の不一致、他の走行指令との競合、手動停止で出力をゼロにする。異常後は距離確認と開始をやり直す。')
bullet('障害物停止ONではLiDAR中心から全周半径0.50mと進行側の空間を確認する。物理非常停止はモーター電源の遮断系で行う。')
h('8 テストと評価目標',1)
p('以下はMVPの評価目標案であり、達成済みの数値ではない。障害物停止ONで条件を揃え、初回の実機試験は最大3秒とする。距離・指令・停止理由・左右出力と目視結果を記録する。')
table(['試験','合格の目安'],[
 ['人物認識と距離対応','正面・左右の条件で各3回確認する。選択対象を保持し、別人への接近と曖昧な距離での開始は0件。'],
 ['向き合わせと接近','約1.50mから接近し、実測1.25±0.10mでの停止を3回連続で達成する。衝突・後退は0件。'],
 ['異常と手動停止','人物消失、点群途絶、距離急変、手動停止を各3回確認する。出力ゼロとなり、自動再発進は0件。'],
 ['ESP32通信途絶','300msの通信監視による停止処理と左右出力ゼロを確認する。実際の停止時間と距離は別に実測する。']
],[42,128],8.5)
p('人物認識と静止測距、分離環境での制御試験は確認済みで、実機の接近・停止は未確認。カメラとLiDARの校正、顔向きの基準、左右駆動のばらつきを調整し、測距と停止位置の再現性を評価する。')

# Attach page breaks to the following heading so a full previous page does
# not push an otherwise empty break paragraph onto a blank page.
for paragraph in list(doc.paragraphs):
    if paragraph._p.xpath('.//w:br[@w:type="page"]') and not paragraph.text.strip():
        following=paragraph._p.getnext()
        if following is not None and following.tag==qn('w:p'):
            properties=following.find(qn('w:pPr'))
            if properties is None:
                properties=OxmlElement('w:pPr');following.insert(0,properties)
            properties.append(OxmlElement('w:pageBreakBefore'))
            paragraph._p.getparent().remove(paragraph._p)

# Explicit black for every text style and run; no automatic or theme colors.
for st in doc.styles:
    if hasattr(st,'font'):
        st.font.color.rgb=RGBColor(0,0,0)
for part in [doc._element,doc.styles._element]:
    for color in part.xpath('.//w:color'):
        for attr in list(color.attrib):
            del color.attrib[attr]
        color.set(qn('w:val'),'000000')
for q in doc.paragraphs:
    for r in q.runs:
        r.font.color.rgb=RGBColor(0,0,0)
for t in doc.tables:
    for row_index,row in enumerate(t.rows):
        for cell in row.cells:
            for sh in cell._tc.xpath('.//w:shd'):
                sh.set(qn('w:fill'),'F2F2F2' if row_index==0 else 'FFFFFF')
            for q in cell.paragraphs:
                for r in q.runs:
                    r.font.color.rgb=RGBColor(0,0,0)

out=ROOT/'MIRS2601_人物接近_自律移動MVP設計書_補足版.docx'
doc.save(out)

# Also normalize alternate Word effect styles retained by the base template.
from zipfile import ZipFile, ZIP_DEFLATED
from lxml import etree
with ZipFile(out) as archive:
    entries=[(info,archive.read(info.filename)) for info in archive.infolist()]
with ZipFile(out,'w',ZIP_DEFLATED) as archive:
    for info,data in entries:
        if info.filename.startswith('word/') and info.filename.endswith('.xml'):
            tree=etree.fromstring(data)
            for color in tree.xpath('.//w:color',namespaces={'w':'http://schemas.openxmlformats.org/wordprocessingml/2006/main'}):
                color.attrib.clear()
                color.set(qn('w:val'),'000000')
            if info.filename=='word/stylesWithEffects.xml':
                for border in tree.xpath('.//w:pBdr',namespaces={'w':'http://schemas.openxmlformats.org/wordprocessingml/2006/main'}):
                    border.getparent().remove(border)
            data=etree.tostring(tree,encoding='UTF-8',xml_declaration=True,standalone=True)
        archive.writestr(info,data)
print(out)
print('paragraphs',len(doc.paragraphs),'tables',len(doc.tables),'figures',len(doc.inline_shapes))
