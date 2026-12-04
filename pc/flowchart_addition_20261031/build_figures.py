from pathlib import Path
from html import escape
import json

ROOT = Path(__file__).resolve().parent
ASSETS = ROOT / 'assets'
ASSETS.mkdir(exist_ok=True)


class SVG:
    def __init__(self, width, height):
        self.width, self.height = width, height
        self.parts = [f'<svg xmlns="http://www.w3.org/2000/svg" width="{width}" height="{height}" viewBox="0 0 {width} {height}">',
                      '<defs><marker id="arrow" viewBox="0 0 12 12" refX="10" refY="6" markerWidth="9" markerHeight="9" orient="auto-start-reverse"><path d="M 0 0 L 12 6 L 0 12 z" fill="black"/></marker></defs>',
                      f'<rect width="{width}" height="{height}" fill="white"/>',
                      '<g fill="black" stroke="black" stroke-width="3" font-family="Yu Gothic, BIZ UDGothic, sans-serif">']

    def text(self, x, y, text, size=31, anchor='middle', bold=False, line=1.35):
        lines = text.split('\n')
        y0 = y - (len(lines)-1)*size*line/2
        tspans = ''.join(f'<tspan x="{x}" y="{y0+i*size*line}">{escape(v)}</tspan>' for i,v in enumerate(lines))
        self.parts.append(f'<text x="{x}" y="{y}" font-size="{size}" font-weight="{"bold" if bold else "normal"}" text-anchor="{anchor}" dominant-baseline="central" stroke="none">{tspans}</text>')

    def rect(self, x, y, w, h, text='', size=31, radius=0, fill='white', bold=False):
        self.parts.append(f'<rect x="{x}" y="{y}" width="{w}" height="{h}" rx="{radius}" fill="{fill}"/>')
        if text:
            self.text(x+w/2,y+h/2,text,size,bold=bold)

    def diamond(self, x, y, w, h, text):
        self.parts.append(f'<path d="M {x} {y-h/2} L {x+w/2} {y} L {x} {y+h/2} L {x-w/2} {y} Z" fill="white"/>')
        self.text(x,y,text,31)

    def line(self, points, arrow=False, width=3):
        self.parts.append('<polyline points="'+' '.join(f'{x},{y}' for x,y in points)+f'" fill="none" stroke-width="{width}"'+(' marker-end="url(#arrow)"' if arrow else '')+'/>')

    def dot(self,x,y,r=6):
        self.parts.append(f'<circle cx="{x}" cy="{y}" r="{r}" fill="black" stroke="none"/>')

    def ground(self,x,y):
        self.line([(x,y),(x,y+18)])
        for dy,half in [(18,26),(29,17),(40,8)]:
            self.line([(x-half,y+dy),(x+half,y+dy)])

    def net(self,x,y,label,down=True):
        self.text(x,y-25,label,31,bold=True)
        self.line([(x,y),(x,y+40 if down else y-40)])

    def save(self, name):
        path=ASSETS/name
        path.write_text('\n'.join(self.parts+['</g></svg>']),encoding='utf-8')
        return path


# A decision flowchart. A connection crossing is avoided throughout.
s=SVG(1500,1800)
s.rect(625,20,250,70,'開始',34,35)
s.rect(475,140,550,95,'人物を認識して対象を選択',32)
s.rect(475,285,550,100,'約1.5mで人物と距離を確認\n走行なし',31)
s.diamond(750,490,550,140,'人物と距離の基準を\n確認できたか')
s.rect(70,425,310,120,'対象と距離を\n確認し直す',31)
s.diamond(750,670,550,140,'走行モードで\n開始要求があるか')
s.rect(1140,610,330,120,'確認して待機\n走行しない',31)
s.diamond(750,860,550,140,'人物・距離・通信は\n正常か')
s.diamond(750,1050,550,140,'停止要求または\n時間上限か')
s.rect(1140,895,330,215,'出力ゼロで中止\n理由を通知\n再開は基準確認から',30,16)
s.diamond(750,1240,550,140,'対象までの距離が\n1.0m以下か')
s.rect(1140,1180,330,120,'出力ゼロ\n接近完了を通知',31,40)
s.diamond(750,1430,550,140,'対象の方向を\n向いているか')
s.rect(70,1365,310,135,'短時間旋回\n停止して\n新しい画像を待つ',30)
s.rect(475,1550,550,110,'停止保護を通して前進\n距離を再計測',31)
for y1,y2 in [(90,140),(235,285),(385,420),(560,600),(740,790),(930,980),(1120,1170),(1310,1360),(1500,1550)]:
    s.line([(750,y1),(750,y2)],True)
s.line([(475,490),(380,490)],True)
s.text(425,465,'いいえ',27)
s.line([(70,490),(30,490),(30,187),(475,187)],True)
s.text(800,593,'はい',27)
s.line([(1025,670),(1140,670)],True)
s.text(1080,645,'いいえ',27)
s.line([(1470,670),(1483,670),(1483,575),(750,575)])
s.dot(750,575,5)
s.text(800,764,'はい',27)
s.line([(1025,860),(1305,860),(1305,895)],True)
s.text(1090,836,'いいえ',27)
s.text(800,951,'はい',27)
s.line([(1025,1050),(1140,1050)],True)
s.text(1080,1025,'はい',27)
s.text(810,1140,'いいえ',27)
s.line([(1025,1240),(1140,1240)],True)
s.text(1080,1214,'はい',27)
s.text(810,1331,'いいえ',27)
s.line([(475,1430),(380,1430)],True)
s.text(425,1406,'いいえ',27)
s.text(800,1520,'はい',27)
s.line([(225,1500),(225,1730),(30,1730),(30,860),(475,860)],True)
s.line([(750,1660),(750,1730),(225,1730)])
s.dot(225,1730,5)
s.text(750,1770,'旋回も停止保護を通す。障害物で進めない間も時間上限を監視する。',27)
s.save('flowchart.svg')


# Motor driver schematic. Shared net labels avoid ambiguous wire crossings.
s=SVG(1500,1530)
s.text(50,42,'モーター用電源',33,anchor='start',bold=True)
s.line([(50,125),(270,125)])
s.text(105,95,'＋',31)
s.rect(270,80,340,90,'非常停止の遮断回路',31)
s.line([(610,125),(760,125)])
s.text(790,125,'+VM',33,anchor='start',bold=True)
s.line([(50,200),(160,200)])
s.text(105,172,'−',31)
s.ground(160,200)
s.rect(60,330,370,980)
s.text(245,380,'ESP32',39,bold=True)
s.line([(245,310),(245,330)])
s.text(245,280,'USB 給電・通信',30)
s.text(245,1240,'GND',31)
s.line([(245,1310),(245,1360)])
s.ground(245,1360)
for side,y,gpio_pwm,gpio_dir in [('左',350,26,27),('右',950,32,33)]:
    s.rect(760,y,360,330)
    s.text(940,y+53,f'MD10C R3 {side}',32,bold=True)
    # Control inputs. The terminal numbers are the control connector numbers.
    for label,gpio,dy in [('PWM',gpio_pwm,120),('DIR',gpio_dir,220)]:
        yy=y+dy
        s.text(245,yy-12,f'GPIO{gpio}',33,bold=True)
        s.text(245,yy+30,f'{label}_{"L" if side=="左" else "R"}',27)
        s.line([(430,yy),(760,yy)])
        s.text(780,yy,f'{label} ({2 if label=="PWM" else 3})',29,anchor='start')
    # Driver power and signal reference.
    s.line([(1040,y-70),(1040,y)])
    s.text(1040,y-100,'+VM',33,bold=True)
    s.text(1100,y-21,'VM＋',27)
    s.text(840,y+298,'GND (1)',27)
    s.text(1040,y+298,'VM−',27)
    for x in [840,1040]:
        s.line([(x,y+330),(x,y+365)])
        s.ground(x,y+365)
    # Two motor terminals are distinct and must not be connected together.
    s.text(1093,y+120,'A',29)
    s.text(1093,y+220,'B',29)
    cy=y+170
    s.parts.append(f'<circle cx="1330" cy="{cy}" r="70" fill="white"/>')
    s.text(1330,cy,'M',48,bold=True)
    s.line([(1120,y+120),(1190,y+120),(1190,cy-70),(1330,cy-70)])
    s.line([(1120,y+220),(1220,y+220),(1220,cy+70),(1330,cy+70)])
    s.text(1330,cy+125,f'{side}モーター',31)
s.text(750,1470,'GPIO番号を表示。端子の描画位置は実際のコネクタ配列を示さない。',29)
s.save('motor_circuit.svg')


# Encoder divider schematic. All four A/B signals have separate resistor pairs.
s=SVG(1500,1580)
s.rect(1150,110,320,1350)
s.text(1310,180,'ESP32',39,bold=True)
for side,top,rows in [('左',110,[(300,'A',21),(600,'B',23)]),('右',810,[(1000,'A',16),(1300,'B',18)])]:
    s.rect(50,top,220,580)
    s.text(160,top+100,f'{side}\nエンコーダー',31,bold=True)
    s.line([(160,top-45),(160,top)])
    s.text(160,top-72,'+5V',33,bold=True)
    s.text(160,top+24,'VCC',27)
    s.text(160,top+542,'GND',28)
    s.line([(160,top+580),(160,top+590),(300,top+590)])
    s.ground(300,top+590)
    for yy,phase,gpio in rows:
        s.text(239,yy,phase,33,bold=True)
        s.line([(270,yy),(400,yy)])
        s.rect(400,yy-20,170,40)
        s.text(485,yy-52,'4.7kΩ',33)
        s.line([(570,yy),(750,yy),(1150,yy)])
        s.dot(750,yy)
        s.line([(750,yy),(750,yy+65)])
        s.rect(730,yy+65,40,100)
        s.text(800,yy+115,'8.0kΩ',33,anchor='start')
        s.line([(750,yy+165),(750,yy+190)])
        s.ground(750,yy+190)
        s.text(965,yy-35,'約3.15V',31)
        s.text(1310,yy-12,f'GPIO{gpio}',35,bold=True)
        s.text(1310,yy+34,f'{phase}_{"L" if side=="左" else "R"}',29)
s.text(1310,1415,'GND',29)
s.line([(1310,1460),(1310,1490)])
s.ground(1310,1490)
s.save('encoder_circuit.svg')

(ROOT/'qa'/'diagram_spec.json').write_text(json.dumps({
    'motor_pins':{'PWM_L':26,'DIR_L':27,'PWM_R':32,'DIR_R':33},
    'encoder_pins':{'A_L':21,'B_L':23,'A_R':16,'B_R':18},
    'resistors_kohm':{'series':4.7,'to_ground':8.0},
    'divider_at_5V':5*8/(4.7+8),
    'signal_voltages':'PWM/DIR 3.3V; encoder output nominal 5V divided to approx 3.15V',
},ensure_ascii=False,indent=2),encoding='utf-8')
print('SVG figures created:',*[p.name for p in ASSETS.glob('*.svg')])
