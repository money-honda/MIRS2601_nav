from pathlib import Path
import shutil, datetime
root=Path('/home/mirs2601/mirs260x_migration')
p=root/'firmware/mirs_esp_pio/include/hardware_config.hpp'
s=p.read_text()
changes={'PIN_ENC_A_L':21,'PIN_ENC_B_L':23,'PIN_ENC_A_R':16,'PIN_ENC_B_R':18}
import re
for name,value in changes.items():
    s,count=re.subn(r'(?m)^#define '+name+r' \d+$',f'#define {name} {value}',s)
    if count!=1: raise RuntimeError('Unexpected definition '+name)
expected={**changes,'PIN_PWM_L':26,'PIN_DIR_L':27,'PIN_PWM_R':32,'PIN_DIR_R':33}
for name,value in expected.items():
    if not re.search(r'(?m)^#define '+name+' '+str(value)+r'$',s): raise RuntimeError(name+' mismatch')
if len(set(expected.values()))!=8: raise RuntimeError('Duplicate pin')
backup=p.with_name(p.name+'.before-20261014-'+datetime.datetime.now().strftime('%H%M%S'))
shutil.copy2(p,backup)
s=s.replace('// Physical sides viewed from behind looking forward; verified by hand rotation.',
            '// Physical sides viewed from behind looking forward; wiring table updated 2026-10-14.\n// Verify encoder direction by hand before motor operation.')
p.write_text(s)
print('Backup:',backup)
print('Updated:',expected)
