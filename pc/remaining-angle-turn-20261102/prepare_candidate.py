"""Build a candidate from the latest snapshot; never deploy an old whole file."""
from pathlib import Path
import difflib
import hashlib
import json
import shutil

ROOT = Path(__file__).resolve().parent
CURRENT = ROOT / 'current'
CANDIDATE = ROOT / 'candidate'
REFERENCE = ROOT.parent / 'angle-turn-speed-20261101/candidate'


def replace_once(text, old, new):
    assert text.count(old) == 1, old[:100]
    return text.replace(old, new)


def write_candidate(name, text):
    target = CANDIDATE / name
    target.parent.mkdir(parents=True, exist_ok=True)
    newline = '\r\n' if b'\r\n' in (CURRENT / name).read_bytes() else '\n'
    target.write_text(text, encoding='utf-8', newline=newline)


for name in ['tools/turn_settings.py', 'tools/staged_turn.py']:
    target = CANDIDATE / name
    target.parent.mkdir(parents=True, exist_ok=True)
    # The reference contains only the speed profile design; shared navigation
    # and firmware integration below are patched against the CURRENT snapshot.
    source = (REFERENCE / name).read_text(encoding='utf-8')
    if name.endswith('turn_settings.py'):
        source = source.replace('2026-11-01 pending:', '2026-11-02 candidate:')
        source = replace_once(source,
            '    slow_estimated_deg_s=SLOW_ESTIMATED_TURN_DEG_S,coarse_start_deg=COARSE_TURN_START_DEG,',
            '    slow_estimated_deg_s=SLOW_ESTIMATED_TURN_DEG_S,\n'
            '    wheel_base_m=.397,pwm_gain=300.,slow_min_pwm=35.,fast_min_pwm=60.,max_pwm=100.,fast_wheel_speed=.15,\n'
            '    coarse_start_deg=COARSE_TURN_START_DEG,')
    else:
        source = replace_once(source,
            "    rate=s['coarse_estimated_deg_s'] if fast else s['slow_estimated_deg_s']\n"
            '    # Respect a lower global angular cap in both the command and timing model.\n'
            "    selected=s['fast_angular_speed'] if fast else s['slow_angular_speed']\n"
            "    return ('fast' if fast else 'slow'),math.copysign(speed,error),rate*speed/selected\n",
            '    # The firmware PWM floor, rather than the requested rad/s alone,\n'
            '    # determines the provisional physical rate. A lower global cap must\n'
            '    # not lengthen a pulse while the motor still sits on the same floor.\n'
            "    wheel=s['wheel_base_m']*speed/2\n"
            "    high=wheel>=s['fast_wheel_speed']\n"
            "    floor=s['fast_min_pwm'] if high else s['slow_min_pwm']\n"
            "    pwm=min(s['max_pwm'],max(floor,wheel*s['pwm_gain']))\n"
            "    rate=s['coarse_estimated_deg_s'] if high else s['slow_estimated_deg_s']\n"
            "    return ('fast' if fast else 'slow'),math.copysign(speed,error),rate*pwm/floor\n")
        source = replace_once(source,
            "            fine_rate=s['fine_estimated_deg_s']*abs(angular)/s['slow_angular_speed']\n",
            "            fine_rate=s['fine_estimated_deg_s']*estimated_rate/s['slow_estimated_deg_s']\n")
    write_candidate(name, source)

name = 'tools/pin_navigation.py'
source = (CURRENT / name).read_text(encoding='utf-8')
source = replace_once(source, 'from staged_turn import StagedTurn,bearing_error',
                      'from staged_turn import StagedTurn,bearing_error,turn_profile')
source = replace_once(source,
    "        if TURN_SETTINGS['enabled'] and abs(error)>TURN_IN_PLACE_THRESHOLD_RAD and abs(linear)<1e-9:\n",
    "        if abs(linear)<1e-9 and abs(angular)>1e-9:\n"
    "            _,angular,_=turn_profile(error,MAX_ANGULAR_SPEED)\n"
    "        if TURN_SETTINGS['enabled'] and abs(error)>TURN_IN_PLACE_THRESHOLD_RAD and abs(linear)<1e-9:\n")
source = replace_once(source,
    "                           'turn_settings_id':TURN_SETTINGS_ID,'staged_turn_enabled':TURN_SETTINGS['enabled'],\n",
    "                           'turn_speed_profile':self.turn.speed_profile,\n"
    "                           'fast_turn_threshold_deg':TURN_SETTINGS['fast_threshold_deg'],\n"
    "                           'fast_turn_angular_speed_rad_s':TURN_SETTINGS['fast_angular_speed'],\n"
    "                           'slow_turn_angular_speed_rad_s':TURN_SETTINGS['slow_angular_speed'],\n"
    "                           'turn_settings_id':TURN_SETTINGS_ID,'staged_turn_enabled':TURN_SETTINGS['enabled'],\n")
write_candidate(name, source)

name = 'firmware/mirs_esp_pio/src/main.cpp'
source = (CURRENT / name).read_text(encoding='utf-8')
source = replace_once(source,
    'const double left_minimum = pure_turn ? OPEN_LOOP_TURN_MIN_PWM_L : 0.;',
    'const double left_minimum = pure_turn ? open_loop_turn_minimum(l_vel_cmd,r_vel_cmd,true) : 0.;')
source = replace_once(source,
    'const double right_minimum = pure_turn ? OPEN_LOOP_TURN_MIN_PWM_R : 0.;',
    'const double right_minimum = pure_turn ? open_loop_turn_minimum(l_vel_cmd,r_vel_cmd,false) : 0.;')
target = CANDIDATE / name
target.parent.mkdir(parents=True, exist_ok=True)
write_candidate(name, source)

name = 'firmware/mirs_esp_pio/include/open_loop_control.hpp'
source = (CURRENT / name).read_text(encoding='utf-8')
reference = (REFERENCE / 'firmware/include/open_loop_control.hpp').read_text(encoding='utf-8')
addition = reference.split('// Smaller angular requests', 1)[1].split('static_assert(OPEN_LOOP_TURN_MIN_PWM_L', 1)[0]
source = replace_once(source, 'static_assert(OPEN_LOOP_TURN_MIN_PWM_L',
    '// Smaller angular requests' + addition + 'static_assert(OPEN_LOOP_TURN_MIN_PWM_L')
addition = reference.split('inline double open_loop_turn_minimum', 1)[1].split('inline double open_loop_step', 1)[0]
source = replace_once(source, 'inline double open_loop_step',
    'inline double open_loop_turn_minimum' + addition + 'inline double open_loop_step')
target = CANDIDATE / name
target.parent.mkdir(parents=True, exist_ok=True)
write_candidate(name, source)

files = sorted(p.relative_to(CANDIDATE).as_posix() for p in CANDIDATE.rglob('*') if p.is_file() and '__pycache__' not in str(p))
manifest = {'base': {}, 'candidate': {}}
diff = []
for name in files:
    before, after = (CURRENT / name).read_bytes(), (CANDIDATE / name).read_bytes()
    if before == after:
        continue
    manifest['base'][name] = hashlib.sha256(before).hexdigest()
    manifest['candidate'][name] = hashlib.sha256(after).hexdigest()
    diff.extend(difflib.unified_diff(before.decode('utf-8').splitlines(True), after.decode('utf-8').splitlines(True),
                                     'a/' + name, 'b/' + name))
(ROOT / 'manifest.json').write_text(json.dumps(manifest, indent=2), encoding='utf-8')
(ROOT / 'changes.patch').write_text(''.join(diff), encoding='utf-8')
print('Prepared changed files:', ', '.join(manifest['candidate']))
