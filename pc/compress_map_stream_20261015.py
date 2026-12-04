from pathlib import Path
import shutil
p=Path('/home/mirs2601/mirs260x_migration/tools/map_ssh_stream.py')
s=p.read_text()
if 'from bridge_codec import encode' in s:raise RuntimeError('Already updated')
shutil.copy2(p,p.with_name('map_ssh_stream.py.before-compression-20261015'))
s=s.replace('import json','import json\nfrom bridge_codec import encode',1)
s=s.replace("print(json.dumps({'topic': topic, 'message': message_to_ordereddict(msg)}, separators=(',', ':')), flush=True)","print(encode({'topic': topic, 'message': message_to_ordereddict(msg)}), flush=True)")
s=s.replace("print(json.dumps({'topic': '/scan_in_map', 'message': packet}, separators=(',', ':')), flush=True)","print(encode({'topic': '/scan_in_map', 'message': packet}), flush=True)")
if s.count('print(encode(')!=2:raise RuntimeError('Unexpected source')
compile(s,str(p),'exec');p.write_text(s)
print('Compressed map/scan stream enabled')
