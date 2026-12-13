"""R02 bench commands via live SWD; no Flash programming, reset or CPU halt.

Uses the exact ELF's DTCM UART RX ring. PD9 must have no external UART sender.
Only for this firmware; not a generic ST-LINK serial adapter. Default: offline.
"""
import argparse
import csv
import json
import math
import re
import struct
import sys
import time
from pathlib import Path
from flash_guided import ROOT, STEM, offline, runtime_layout, compare_image, now

WHEELS = ['FL', 'FR', 'RL', 'RR']
NAMES = ['IDLE','FOLLOW','SEARCH','CROSS','MANUAL','TEST','APPROACH','AT_STATION','DONE','FAULT']
CALIBRATION_FIELDS = ('cpr', 'enc', 'motor')
CALIBRATION_KEYS = tuple(f'{field}_{wheel.lower()}' for field in CALIBRATION_FIELDS for wheel in WHEELS)


def validate_command(text):
    """Whitelist bench actions; deliberately exclude run/resume and arbitrary RAM writes."""
    a = text.split()
    if a in [['stop'], ['zero'], ['ready']]:
        return False
    if len(a) == 4 and a[0] == 'test' and a[1] in WHEELS:
        duty, ms = float(a[2]), float(a[3])
        if math.isfinite(duty) and abs(duty) <= .25 and ms.is_integer() and 100 <= ms <= 1000:
            return True
    if len(a) == 5 and a[0] == 'drive':
        x, y, w, ms = map(float, a[1:])
        if all(map(math.isfinite, [x,y,w,ms])) and abs(x) <= .05 and abs(y) <= .05 and abs(w) <= .3 and ms.is_integer() and 100 <= ms <= 3000:
            return True
    if len(a) == 3 and a[0] == 'set' and re.fullmatch(r'(cpr|enc|motor)_(fl|fr|rl|rr)', a[1]):
        v = float(a[2])
        if math.isfinite(v) and ((a[1].startswith('cpr_') and 20 <= v <= 1e6) or
                               (not a[1].startswith('cpr_') and v in [-1,1])):
            return False
    raise ValueError('Unsupported command or bench limit exceeded')


def enqueue(target, symbols, command):
    """Publish only after all payload bytes are present. No concurrent UART producer allowed."""
    validate_command(command)
    data = (command + '\n').encode('ascii')
    if len(data) >= 128 or any(c in command for c in '\r\n'):
        raise RuntimeError('One short command per operation')
    w = target.read16(symbols['rx_write'])
    r = target.read16(symbols['rx_read'])
    if w != r or not 0 <= w < 256 or target.read8(symbols['rx_overflow']):
        raise RuntimeError('RX queue is not empty/healthy; no command sent')
    for index, byte in enumerate(data):
        target.write8(symbols['rx'] + ((w + index) & 255), byte)
    target.flush()
    if target.read16(symbols['rx_write']) != w or target.read16(symbols['rx_read']) != r:
        raise RuntimeError('Concurrent serial input detected; command not published')
    target.write16(symbols['rx_write'], (w + len(data)) & 255)
    target.flush()


def snapshot(target, symbols, types):
    base = symbols['robot']
    def rb(name):
        return target.read8(base + types['Robot'][name]['offset'])
    params_base = base + types['Robot']['p']['offset']
    def array(name, fmt, count=4):
        offset = params_base + types['Params'][name]['offset']
        return list(struct.unpack('<' + fmt * count,
                    bytes(target.read_memory_block8(offset, struct.calcsize('<'+fmt*count)))))
    return {'tick':target.read32(symbols['uwTick']), 'state':rb('state'), 'fault':rb('fault'),
            'ready':target.read8(params_base + types['Params']['calibrated']['offset']),
            'counts':list(struct.unpack('<4i',bytes(target.read_memory_block8(symbols['totals'],16)))),
            'cpr':array('cpr','f'), 'enc':array('encoder_sign','b'), 'motor':array('motor_sign','b')}


def show(s):
    name = NAMES[s['state']] if s['state'] < len(NAMES) else '?'
    print(f"tick={s['tick']} state={name} fault={s['fault']} ready={s['ready']} "
          f"FL/FR/RL/RR={s['counts']} CPR={s['cpr']} enc={s['enc']} motor={s['motor']}", flush=True)


def calibration_values(state):
    values = {'calibrated': state['ready']}
    for field in CALIBRATION_FIELDS:
        for wheel, value in zip(WHEELS, state[field]):
            values[f'{field}_{wheel.lower()}'] = float(f'{value:.7g}') if field == 'cpr' else value
    return values


def calibration_commands(values):
    if (not isinstance(values, dict) or set(values) != {*CALIBRATION_KEYS, 'calibrated'}
            or type(values['calibrated']) is not int or values['calibrated'] != 1):
        raise ValueError('Expected a calibrated four-wheel profile with all CPR and direction values')
    commands = []
    for key in CALIBRATION_KEYS:
        value = values[key]
        if type(value) not in (int, float):
            raise ValueError('Expected a numeric value for ' + key)
        command = f'set {key} {value}'
        validate_command(command)
        commands.append(command)
    return commands + ['ready']


def acknowledge(target, symbols, types, command):
    """Read RAM state to confirm effect; do not confuse queue consumption with success."""
    a = command.split()
    end = time.monotonic() + .8
    while time.monotonic() < end:
        s = snapshot(target, symbols, types)
        if s['fault'] and a[0] != 'stop':
            raise RuntimeError('Firmware fault: ' + str(s['fault']))
        consumed = target.read16(symbols['rx_read']) == target.read16(symbols['rx_write'])
        ok = False
        if consumed:
            if a[0] == 'stop': ok = s['state'] == 0 and s['fault'] == 0
            elif a[0] == 'zero': ok = s['counts'] == [0,0,0,0]
            elif a[0] == 'ready': ok = s['ready'] == 1
            elif a[0] in ['test','drive']: ok = s['state'] == (5 if a[0] == 'test' else 4)
            elif a[0] == 'set':
                key, wheel = a[1].split('_')
                actual = s[key][WHEELS.index(wheel.upper())]
                ok = math.isclose(actual,float(a[2]),rel_tol=1e-5,abs_tol=1e-5)
        if ok:
            print('COMMAND EFFECT CONFIRMED:',command,flush=True)
            return
        time.sleep(.02)
    raise RuntimeError('Command effect not confirmed; stop and inspect before retrying')


def observe(target, symbols, types, seconds, path):
    baseline = snapshot(target,symbols,types)['counts']
    with path.open('w',newline='',encoding='utf-8-sig') as f:
        writer=csv.writer(f);writer.writerow(['time','tick','state','fault','ready','FL','FR','RL','RR','dFL','dFR','dRL','dRR'])
        end=time.monotonic()+seconds
        while True:
            s=snapshot(target,symbols,types);show(s)
            delta=[((a-b+0x80000000)&0xffffffff)-0x80000000 for a,b in zip(s['counts'],baseline)]
            writer.writerow([now().isoformat(),s['tick'],s['state'],s['fault'],s['ready'],*s['counts'],*delta]);f.flush()
            if s['fault']:raise RuntimeError('Firmware fault: '+str(s['fault']))
            if time.monotonic() >= end:break
            time.sleep(.10)


def operate(args):
    _, ih = offline()
    symbols, types = runtime_layout()
    for name in ['rx','rx_write','rx_read','rx_overflow','totals','robot','uwTick']:
        if name not in symbols or not 0x20000000 <= symbols[name] < 0x20020000:
            raise RuntimeError('Expected DTCM symbol missing: '+name)
    if args.mode == 'offline':
        print('BENCH OFFLINE PASS; no USB or target access')
        return
    if not args.hardware_ready:
        raise RuntimeError('Confirm power, wiring and physical isolation before --hardware-ready')
    motion = args.mode == 'send' and validate_command(args.command)
    if args.mode in ('send','load-profile') and not args.uart_unused:
        raise RuntimeError('PD9 must have no UART transmitter; confirm --uart-unused')
    if motion and not args.allow_motion:
        raise RuntimeError('Motion needs explicit --allow-motion')
    if args.mode in ('save-profile','load-profile'):
        if not args.command:
            raise ValueError('Profile file path required')
        profile_path = Path(args.command).resolve()
        if args.mode == 'load-profile':
            values = json.loads(profile_path.read_text(encoding='utf-8-sig'))
            commands = calibration_commands(values)
    from pyocd.core.helpers import ConnectHelper
    from pyocd.core.target import Target
    found=ConnectHelper.get_all_connected_probes(blocking=False)
    if len(found)!=1 or 'stlink' not in type(found[0]).__name__.lower() or found[0].unique_id!=args.probe_id:
        raise RuntimeError('Expected exactly the selected ST-LINK')
    session=ConnectHelper.session_with_chosen_probe(unique_id=args.probe_id,blocking=False,auto_open=True,
        options={'target_override':'stm32h743xx','connect_mode':'attach','frequency':1000000,
                 'auto_unlock':False,'resume_on_disconnect':False})
    folder=ROOT/'reports/SWD台架测试';folder.mkdir(parents=True,exist_ok=True)
    path=folder/(now().strftime('%Y%m%d_%H%M%S_%f')+'.csv')
    with session:
        target=session.target
        if target.get_state()!=Target.State.RUNNING:
            raise RuntimeError('CPU is not running; no automatic reset or resume')
        if (target.read32(0x5C001000)&0xfff)!=0x450 or target.read16(0x1FF1E880)!=2048:
            raise RuntimeError('Target identity/capacity mismatch')
        print('Checking target Flash against exact ELF/HEX ...',flush=True)
        print('READBACK MATCH:',compare_image(target,ih),'bytes',flush=True)
        first=snapshot(target,symbols,types);time.sleep(.08)
        current=snapshot(target,symbols,types);show(current)
        gap=(current['tick']-first['tick'])&0xffffffff
        if not 0 < gap < 2000:raise RuntimeError('Application clock not progressing')
        if args.mode in ('save-profile','load-profile'):
            if current['state'] != 0 or current['fault']:
                raise RuntimeError('Profile operations require fault-free IDLE')
            if args.mode == 'save-profile':
                values = calibration_values(current)
                calibration_commands(values)
                with profile_path.open('x', encoding='utf-8') as stream:
                    json.dump(values, stream, ensure_ascii=False, indent=2)
                    stream.write('\n')
                if json.loads(profile_path.read_text(encoding='utf-8')) != values:
                    raise RuntimeError('Profile file verification failed')
                print('PROFILE SAVED AND VERIFIED:',profile_path,flush=True)
            else:
                for command in commands:
                    enqueue(target,symbols,command)
                    acknowledge(target,symbols,types,command)
                final = snapshot(target,symbols,types)
                actual = calibration_values(final)
                matches = all(math.isclose(actual[key], values[key], rel_tol=1e-6) for key in values)
                if final['state'] != 0 or final['fault'] or not matches:
                    raise RuntimeError('Profile readback did not match')
                show(final)
                print('PROFILE APPLIED AND VERIFIED:',profile_path,flush=True)
            return
        if args.mode == 'send':
            if args.command != 'stop' and (current['state']!=0 or current['fault']!=0):
                raise RuntimeError('Need fault-free IDLE before a bench command')
            if args.command.startswith('drive ') and (not current['ready'] or any(v<=0 for v in current['cpr'])):
                raise RuntimeError('Real wheel CPR/direction calibration and ready are required')
            try:
                enqueue(target,symbols,args.command)
                acknowledge(target,symbols,types,args.command)
                seconds = max(2, args.seconds, float(args.command.split()[-1])/1000+.3) if motion else .2
                observe(target,symbols,types,seconds,path)
                if motion:
                    final=snapshot(target,symbols,types)
                    if final['state']!=0:raise RuntimeError('Timed command did not return to IDLE')
            finally:
                if motion:
                    try:enqueue(target,symbols,'stop')
                    except Exception as e:print('STOP transport failed; use physical power switch:',e,file=sys.stderr)
        else:
            if current['state']!=0 or current['fault']!=0:
                raise RuntimeError('Observe mode requires fault-free IDLE; no motion commands sent')
            observe(target,symbols,types,args.seconds,path)
    print('LOG:',path,flush=True)


def self_test():
    for good in ['stop','zero','ready','test FL 0.15 500','test RR -0.2 1000',
                 'set cpr_fl 2000','set enc_rr -1','drive 0.05 0 0 500','drive 0.05 0 0 3000']:
        validate_command(good)
    for bad in ['run','resume','test FL 0.8 500','test FL .1 2000','test ZZ .1 500',
                'drive 1 0 0 500','drive 0.05 0 0 3001','set cpr_fl 11','set enc_fl 0','set cpr_fl nan','stop\nrun']:
        try:validate_command(bad)
        except (ValueError,OverflowError):pass
        else:raise AssertionError('Unsafe input accepted: '+bad)
    symbols={'rx':1000,'rx_write':10,'rx_read':12,'rx_overflow':14}
    class Fake:
        def __init__(self,initial=0):self.mem={10:initial,12:initial};self.commits=0
        def read16(self,a):return self.mem.get(a,0)
        def read8(self,a):return self.mem.get(a,0)
        def write8(self,a,v):self.mem[a]=v
        def write16(self,a,v):self.mem[a]=v;self.commits+=1
        def flush(self):pass
    for initial in [0,250,255]:
        f=Fake(initial);enqueue(f,symbols,'test FL .15 500')
        expected=b'test FL .15 500\n'
        assert bytes(f.mem[1000+((initial+i)&255)] for i in range(len(expected)))==expected
        assert f.mem[10]==(initial+len(expected))&255 and f.commits==1
    f=Fake();f.mem[12]=1
    try:enqueue(f,symbols,'stop')
    except RuntimeError:pass
    else:raise AssertionError('Nonempty RX accepted')
    assert f.commits==0 and 1000 not in f.mem
    class Racing(Fake):
        def flush(self):self.mem[10]=3
    f=Racing()
    try:enqueue(f,symbols,'test FL .15 500')
    except RuntimeError:pass
    else:raise AssertionError('Concurrent writer accepted')
    assert f.commits==0
    print('SELF TEST PASS: command limits, ring wrap, nonempty queue and concurrent writer rejection; no hardware')


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('mode',nargs='?',default='offline',choices=['offline','observe','send','save-profile','load-profile','self-test'])
    p.add_argument('command',nargs='?',default='')
    p.add_argument('--hardware-ready',action='store_true')
    p.add_argument('--uart-unused',action='store_true')
    p.add_argument('--allow-motion',action='store_true')
    p.add_argument('--probe-id',help='ST-LINK serial for hardware operations')
    p.add_argument('--seconds',type=float,default=20)
    args=p.parse_args()
    try:
        if not math.isfinite(args.seconds) or not .1<=args.seconds<=60:raise ValueError('seconds: 0.1..60')
        if args.mode=='self-test':self_test()
        else:operate(args)
    except (Exception,KeyboardInterrupt) as e:
        print('STOP:',e,file=sys.stderr);sys.exit(1)
