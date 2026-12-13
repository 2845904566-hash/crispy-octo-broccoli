"""Validate a captured CONFIG and compile it into calibration.h, no Flash writes at runtime."""
from pathlib import Path
import json,math
ROOT=Path(__file__).resolve().parents[1]
SCHEMA=json.loads((ROOT/'tools/param_schema.json').read_text(encoding='utf-8'))
def generate(profile,allow_ready=False):
    profile={'yaw_kd':0,'station_pause_ms':0,'finish_black_ms':0,'marker_min_black':8,'forward_yaw_trim':0,**profile}
    # Older chassis profiles inherit the cargo defaults from config.c / cargo.h.
    legacy_missing={k for k in ('pickup_m', 'left_trim_m', 'right_trim_m', 'drop_m', 'clear_left_m', 'fifth_seek_m','fifth_advance_m','first4_extra_m','station_follow_ms_1','station_follow_ms_2','station_follow_ms_3','station_follow_ms_4','station_follow_ms_5','tt_initial_ms_left','tt_initial_ms_right','tt_push_ms_left','tt_push_ms_right','tt_extend_ms_left','tt_extend_ms_right','fifth_turn_scale','fifth_turn_max_rps','drop_mps','exit_m','exit_mps','exit_brake_mps2') if k not in profile}
    known={s['key'] for s in SCHEMA}|{'calibrated'}
    extra=set(profile)-known
    if extra:raise ValueError('Unknown parameters: '+','.join(sorted(extra)))
    if set(profile)!=known-legacy_missing:raise ValueError('Capture a COMPLETE config from board before exporting.')
    for key,value in profile.items():
        if not isinstance(value,(int,float)) or not math.isfinite(value):raise ValueError('Invalid '+key)
    for s in SCHEMA:
        if s['key'] in legacy_missing:continue
        if s['kind']!='f' and int(profile[s['key']])!=profile[s['key']]:raise ValueError('Integer required: '+s['key'])
    cpr=[profile['cpr_'+w] for w in ['fl','fr','rl','rr']]
    signs=lambda prefix:[int(profile[prefix+w]) for w in ['fl','fr','rl','rr']]
    if any(v<20 or v>1000000 for v in cpr):raise ValueError('Calibrate four CPRs before export.')
    if any(v not in [-1,1] for v in signs('enc_')+signs('motor_')):raise ValueError('Signs must be +/-1.')
    if profile['calibrated']!=1 or not allow_ready:raise ValueError('Use ready after physical checks, then capture; export requires explicit user action.')
    lines=['/* Generated from a physically checked user profile. */','#ifndef CALIBRATION_H','#define CALIBRATION_H',
           '#define CALIBRATION_VALID 1','#define CAL_CPR {'+','.join(f'{v:.6f}f' for v in cpr)+'}',
           '#define CAL_ENCODER_SIGN {'+','.join(map(str,signs('enc_')))+'}',
           '#define CAL_MOTOR_SIGN {'+','.join(map(str,signs('motor_')))+'}',
           f'#define CAL_GRAY_BLACK_LEVEL {int(profile["gray_black_level"])}',
           f'#define CAL_GRAY_REVERSE {int(profile["gray_reverse"])}',
           '#define CAL_APPLY(p) do { \\']
    for s in SCHEMA:
        if s['key'] in legacy_missing:continue
        value=profile[s['key']]
        literal=f'{value:.6f}f' if s['kind']=='f' else str(int(value))
        lines.append(f'    (p)->{s["expr"]} = {literal}; \\')
    lines+=['} while(0)','#endif','']
    # Backslashes above are emitted literally for preprocessor continuations.
    (ROOT/'Firmware/Inc/calibration.h').write_text('\n'.join(lines),encoding='utf-8')
    return ROOT/'Firmware/Inc/calibration.h'
if __name__=='__main__':
    import argparse
    ap=argparse.ArgumentParser();ap.add_argument('profile');ap.add_argument('--checked',action='store_true')
    a=ap.parse_args();print(generate(json.loads(Path(a.profile).read_text(encoding='utf-8')),a.checked))
