from pathlib import Path
from lxml import etree
ROOT=Path(__file__).resolve().parent
ROOT.joinpath('assets').mkdir(exist_ok=True)
SOURCE=ROOT.parent/'flowchart_addition_20261031/assets/motor_circuit.svg'
tree=etree.parse(str(SOURCE))
ns={'s':'http://www.w3.org/2000/svg'}

# The user confirms the MG5 standard power system up to the MD10C drivers.
# Show its named parts instead of the previous invented interruption block.
g=tree.xpath('/s:svg/s:g',namespaces=ns)[0]
esp=tree.xpath('//s:rect[@x="60" and @y="330"]',namespaces=ns)[0]
for node in list(g)[:list(g).index(esp)]:g.remove(node)
power=etree.Element('{'+ns['s']+'}g')
g.insert(0,power)

def el(tag,**attrs):
    node=etree.SubElement(power,'{'+ns['s']+'}'+tag,**{k:str(v) for k,v in attrs.items()})
    return node

def text(x,y,value,size=30,bold=False):
    node=el('text',x=x,y=y,**{'font-size':size,'text-anchor':'middle',
          'dominant-baseline':'central','font-weight':'bold' if bold else 'normal','stroke':'none'})
    lines=value.split('\n')
    for i,line in enumerate(lines):
        span=etree.SubElement(node,'{'+ns['s']+'}tspan',x=str(x),y=str(y+(i-(len(lines)-1)/2)*size*1.3))
        span.text=line

def wire(points):el('polyline',points=' '.join(f'{x},{y}' for x,y in points),fill='none')

for x,w,label in [(50,290,'走行用バッテリー\n24V'),(430,240,'非常停止\nスイッチ'),(760,320,'電源スイッチング\n基板')]:
    el('rect',x=x,y=80,width=w,height=95,fill='white')
    text(x+w/2,127.5,label,30)
wire([(340,128),(430,128)])
text(385,103,'＋',29)
wire([(670,128),(760,128)])
wire([(1080,128),(1230,128)])
text(1300,128,'+VM',33,True)
el('rect',x=800,y=5,width=240,height=55,fill='white')
text(920,32.5,'電源スイッチ',29)
wire([(920,60),(920,80)])
for x in (195,920):
    wire([(x,175),(x,205),(x,223)])
    for dy,half in [(223,26),(234,17),(245,8)]:wire([(x-half,dy),(x+half,dy)])
text(160,195,'−',29)

# Square motors keep the original two distinct terminal connections.
motors=tree.xpath('//s:circle[@cx="1330"]',namespaces=ns)
assert len(motors)==2
for circle in motors:
    cy=int(circle.get('cy'))
    square=etree.Element('{'+ns['s']+'}rect',
                         x='1260',y=str(cy-70),width='140',height='140',fill='white')
    circle.getparent().replace(circle,square)
for y in (350,950):
    # Two distinct left-side terminals make the motor connections easy to read.
    for old,new in [
        (f'1120,{y+120} 1190,{y+120} 1190,{y+100} 1330,{y+100}',
         f'1120,{y+120} 1260,{y+120}'),
        (f'1120,{y+220} 1220,{y+220} 1220,{y+240} 1330,{y+240}',
         f'1120,{y+220} 1260,{y+220}'),
    ]:
        nodes=tree.xpath('//s:polyline[@points=$old]',namespaces=ns,old=old)
        assert len(nodes)==1,old
        nodes[0].set('points',new)
path=ROOT/'assets/motor_circuit.svg'
tree.write(str(path),encoding='utf-8',xml_declaration=True)
assert '遮断回路' not in path.read_text(encoding='utf-8')
print(path)
