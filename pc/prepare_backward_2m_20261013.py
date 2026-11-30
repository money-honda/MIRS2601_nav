from pathlib import Path
root=Path('/home/mirs2601/mirs260x_migration')
s=(root/'tools/mobile-mapping/forward_2m_check_20261013.py').read_text()
replacements={
    'forward_2m_check':'backward_2m_check',
    'v.linear.x=.10':'v.linear.x=-.10',
    '(latest[1][i]-base[i])*scale':'(base[i]-latest[1][i])*scale',
    '(enc[-1][1][i]-base[i])*scale':'(base[i]-enc[-1][1][i])*scale',
    "requested_speed_m_s']=.10":"requested_speed_m_s']=-.10",
    'forward-2m-result-':'backward-2m-result-',
}
for old,new in replacements.items():
    if old not in s: raise RuntimeError('Missing expected source: '+old)
    s=s.replace(old,new)
compile(s,'backward_2m','exec')
p=root/'tools/mobile-mapping/backward_2m_check_20261013.py'
if p.exists(): raise RuntimeError('Already exists; inspect before repeat')
p.write_text(s)
print('Prepared bounded reverse check; positive distance means backward progress')
