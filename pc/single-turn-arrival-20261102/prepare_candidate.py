from pathlib import Path
import difflib
import hashlib
import json

ROOT=Path(__file__).resolve().parent
CURRENT=ROOT/'current'
CANDIDATE=ROOT/'candidate'
FILES=['tools/staged_turn.py','tools/turn_settings.py','tools/distance_settings.py',
       'firmware/mirs_esp_pio/include/open_loop_control.hpp','firmware/mirs_esp_pio/src/main.cpp']


def once(s,a,b):
    assert s.count(a)==1,a
    return s.replace(a,b)


manifest={'base':{},'candidate':{}}
patch=[]
for name in FILES:
    before=(CURRENT/name).read_bytes()
    s=before.decode('utf-8').replace('\r\n','\n')
    if name.endswith('turn_settings.py'):
        s=once(s,'COARSE_TURN_START_DEG = 20.0','COARSE_TURN_START_DEG = 90.0')
        s=once(s,'FINE_TURN_FRACTION = 0.60','FINE_TURN_FRACTION = 1.0')
        s=once(s,'FINE_TURN_MAX_SECONDS = 0.20','FINE_TURN_MAX_SECONDS = 3.0')
        s=once(s,'TURN_MAX_FINE_PULSES = 8','TURN_MAX_FINE_PULSES = 1')
    elif name.endswith('staged_turn.py'):
        s=once(s,"if self.fine_count>s['max_fine_pulses']:raise ValueError('向きの微調整の回数上限に達したため停止しました')",
                 "if self.fine_count>s['max_fine_pulses']:raise ValueError('一度の残角補正後も許容角度に収まらないため停止しました。旋回速度の実測・調整が必要です')")
        s=once(s,"            duration=min(s['fine_max_seconds'],max(s['fine_min_seconds'],abs(self.error)*s['fine_fraction']/math.radians(fine_rate)))",
                 "            duration=max(s['fine_min_seconds'],abs(self.error)*s['fine_fraction']/math.radians(fine_rate))\n"
                 "            if duration>s['fine_max_seconds']+1e-9:\n"
                 "                raise ValueError('残角を一度に回す時間が上限を超えるため停止しました。旋回設定を確認してください')")
    elif name.endswith('distance_settings.py'):
        s=once(s,'MEASURED_MAP_DISTANCE_M = 1.104097443981705',
                 'MEASURED_MAP_DISTANCE_M = 1.104097443981705\n\n# Fixed goal radius in map metres, independent of trip length and distance correction.\nARRIVAL_RADIUS_M = 0.12')
        s=once(s,'DISTANCE_SETTINGS_ID=hashlib.sha256',
                 "if type(ARRIVAL_RADIUS_M) not in (int,float) or not math.isfinite(ARRIVAL_RADIUS_M) or ARRIVAL_RADIUS_M<=0:\n"
                 "    raise ValueError('Arrival radius must be finite and positive')\n"
                 "SETTINGS['arrival_radius_m']=float(ARRIVAL_RADIUS_M)\n\nDISTANCE_SETTINGS_ID=hashlib.sha256")
        s=once(s,'    return (.05 if distance_m<=1.+1e-9 else .12)*scale','    return ARRIVAL_RADIUS_M')
    elif name.endswith('open_loop_control.hpp'):
        s=once(s,'constexpr double OPEN_LOOP_FAST_TURN_WHEEL_SPEED = .15;',
            'constexpr double OPEN_LOOP_FAST_TURN_WHEEL_SPEED = .15;\n'
            '// Forward-drive floor only. Stops and pure-turn profiles stay separate.\n'
            'constexpr double OPEN_LOOP_FORWARD_MIN_PWM_L = 40.0;\n'
            'constexpr double OPEN_LOOP_FORWARD_MIN_PWM_R = 40.0;\n'
            'static_assert(OPEN_LOOP_FORWARD_MIN_PWM_L>0. && OPEN_LOOP_FORWARD_MIN_PWM_L<=OPEN_LOOP_MAX_PWM,\n'
            '              "Forward left floor must be within PWM cap");\n'
            'static_assert(OPEN_LOOP_FORWARD_MIN_PWM_R>0. && OPEN_LOOP_FORWARD_MIN_PWM_R<=OPEN_LOOP_MAX_PWM,\n'
            '              "Forward right floor must be within PWM cap");')
        s=once(s,'inline double open_loop_step',
            '// Raise both forward targets by one common factor to retain steering.\n'
            'inline void open_loop_forward_boost(double &left,double &right) {\n'
            '    if (!std::isfinite(left) || !std::isfinite(right) || left<=0. || right<=0.) return;\n'
            '    const double scale=std::fmax(1.,std::fmax(OPEN_LOOP_FORWARD_MIN_PWM_L/left,\n'
            '                                            OPEN_LOOP_FORWARD_MIN_PWM_R/right));\n'
            '    left=std::fmin(OPEN_LOOP_MAX_PWM,std::fmax(OPEN_LOOP_FORWARD_MIN_PWM_L,left*scale));\n'
            '    right=std::fmin(OPEN_LOOP_MAX_PWM,std::fmax(OPEN_LOOP_FORWARD_MIN_PWM_R,right*scale));\n'
            '}\n\ninline double open_loop_step')
    else:
        s=once(s,'    const bool pure_turn = !stopped && open_loop_pure_turn(l_vel_cmd, r_vel_cmd);',
            '    const bool pure_turn = !stopped && open_loop_pure_turn(l_vel_cmd, r_vel_cmd);\n'
            '    const bool forward = !stopped && l_vel_cmd>=1e-6 && r_vel_cmd>=1e-6;')
        s=once(s,'    const double left_minimum = pure_turn ? open_loop_turn_minimum(l_vel_cmd,r_vel_cmd,true) : 0.;',
            '    const double left_minimum = pure_turn ? open_loop_turn_minimum(l_vel_cmd,r_vel_cmd,true) : (forward ? OPEN_LOOP_FORWARD_MIN_PWM_L : 0.);')
        s=once(s,'    const double right_minimum = pure_turn ? open_loop_turn_minimum(l_vel_cmd,r_vel_cmd,false) : 0.;',
            '    const double right_minimum = pure_turn ? open_loop_turn_minimum(l_vel_cmd,r_vel_cmd,false) : (forward ? OPEN_LOOP_FORWARD_MIN_PWM_R : 0.);')
        s=once(s,'    const double left_target = stopped ? 0. : open_loop_target(l_vel_cmd, OPEN_LOOP_GAIN_L, left_minimum);',
            '    double left_target = stopped ? 0. : open_loop_target(l_vel_cmd, OPEN_LOOP_GAIN_L, pure_turn ? left_minimum : 0.);')
        s=once(s,'    const double right_target = stopped ? 0. : open_loop_target(r_vel_cmd, OPEN_LOOP_GAIN_R, right_minimum);',
            '    double right_target = stopped ? 0. : open_loop_target(r_vel_cmd, OPEN_LOOP_GAIN_R, pure_turn ? right_minimum : 0.);\n'
            '    if (forward) open_loop_forward_boost(left_target,right_target);')
    # Preserve the snapshot's line endings as well as unrelated source text.
    out=CANDIDATE/name;out.parent.mkdir(parents=True,exist_ok=True)
    out.write_text(s,encoding='utf-8',newline='\r\n' if b'\r\n' in before else '\n')
    after=out.read_bytes()
    if name.endswith('.py'):compile(s,name,'exec')
    manifest['base'][name]=hashlib.sha256(before).hexdigest()
    manifest['candidate'][name]=hashlib.sha256(after).hexdigest()
    patch.extend(difflib.unified_diff(before.decode('utf-8').splitlines(True),after.decode('utf-8').splitlines(True),'a/'+name,'b/'+name))
(ROOT/'manifest.json').write_text(json.dumps(manifest,indent=2),encoding='utf-8')
(ROOT/'changes.patch').write_text(''.join(patch),encoding='utf-8')
print('Prepared five files; straight speed command stays .10 m/s, forward PWM floor becomes 40')
