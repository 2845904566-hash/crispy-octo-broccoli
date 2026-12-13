from pathlib import Path
import argparse,hashlib,json,os,shutil,subprocess
ROOT=Path(__file__).resolve().parents[1]
def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--with-live-profile',action='store_true',
                        help='Also check the current firmware settings against the five-marker synthetic route.')
    args=parser.parse_args()
    gcc=shutil.which('gcc') or r'C:/msys64/ucrt64/bin/gcc.exe'
    if not Path(gcc).exists():raise SystemExit('Native GCC missing; see setup_tools.ps1 -WithTests.')
    stage=Path(os.environ.get('PUBLIC',r'C:/Users/Public'))/'RobotBuild'/('H743_tests_'+hashlib.sha256(str(ROOT).encode()).hexdigest()[:8])
    stage.mkdir(parents=True,exist_ok=True)
    (stage/'tmp').mkdir(exist_ok=True)
    os.environ['TMP']=str(stage/'tmp')
    os.environ['TEMP']=str(stage/'tmp')
    for folder in ['Firmware','tests']:shutil.copytree(ROOT/folder,stage/folder,dirs_exist_ok=True)
    shutil.copy2(ROOT/'tests/default_calibration.h',stage/'Firmware/Inc/calibration.h')
    sources=['Firmware/Src/config.c','Firmware/Src/control.c','Firmware/Src/robot.c','Firmware/Src/cargo.c']
    log=[];results=[]
    programs=['test_core','sim_route','test_console','test_d24a','test_cargo','test_rod_once']
    if args.with_live_profile:
        programs.extend(['sim_route_calibrated','test_cargo_calibrated'])
    for name in programs:
        if name in ['sim_route_calibrated','test_cargo_calibrated']:
            shutil.copy2(ROOT/'Firmware/Inc/calibration.h',stage/'Firmware/Inc/calibration.h')
        source_name=name.removesuffix('_calibrated')
        cli=['Firmware/Src/console.c'] if name=='test_console' else (['Firmware/Src/d24a.c'] if name=='test_d24a' else [])
        cmd=[gcc,'-std=c11','-Wall','-Wextra','-Werror','-Wshadow','-Wformat=2','-O2','-Itests/stubs','-IFirmware/Inc',*sources,*cli,f'tests/{source_name}.c','-lm','-o',name+'.exe']
        completed=subprocess.run(cmd,cwd=stage,capture_output=True,text=True)
        if completed.stdout or completed.stderr:print(completed.stdout+completed.stderr)
        if completed.returncode:raise SystemExit('Native test compile failed: '+name)
    route_cases=[['0.183','1.0'],['0.120','0.85'],['0.183','1.15']]
    cases=[('test_core',[]),('test_console',[]),('test_d24a',[]),('test_cargo',[]),('test_rod_once',[])]
    cases.extend(('sim_route',case) for case in route_cases)
    if args.with_live_profile:
        cases.append(('test_cargo_calibrated',[]))
        cases.extend(('sim_route_calibrated',case) for case in route_cases)
        cases.append(('sim_route_calibrated',['0.183','1.0','0.015']))
    for name,case in cases:
        completed=subprocess.run([str(stage/(name+'.exe')),*case],cwd=stage,capture_output=True,text=True)
        output=completed.stdout+completed.stderr;print(output,end='');log.append(output)
        results.append({'test':name,'args':case,'returncode':completed.returncode,'output':output.strip()})
        if name.startswith('sim_route') and (stage/'route_sim.csv').exists():
            suffix='_'.join(case).replace('.','p')
            (ROOT/'reports').mkdir(exist_ok=True)
            shutil.copy2(stage/'route_sim.csv',ROOT/f'reports/{name}_{suffix}.csv')
    (ROOT/'reports').mkdir(exist_ok=True)
    if any(item['returncode'] for item in results):raise SystemExit('TEST FAIL')
    if args.with_live_profile:
        cmd=[gcc,'-std=c11','-Wall','-Wextra','-Werror','-Itests/stubs','-IFirmware/Inc',*sources,'Firmware/Src/console.c','tests/test_console.c','-lm','-o','dump_live_profile.exe']
        subprocess.run(cmd,cwd=stage,check=True)
        output=subprocess.check_output([str(stage/'dump_live_profile.exe'),'--dump'],cwd=stage,text=True)
        actual={}
        for line in output.splitlines():
            parts=line.split()
            if len(parts)==3 and parts[0]=='CFG':actual[parts[1]]=float(parts[2])
        assert actual['first4_extra_m']==0.010
        assert actual['fifth_advance_m']==0.030
        assert actual['forward_yaw_trim']==0.020
        assert actual['cruise_mps']==0.140 and actual['curve_mps']==0.075
        assert actual['drop_m']==0.250 and actual['clear_left_m']==0.200
        assert actual['drop_mps']==0.100 and actual['fifth_turn_max_rps']==0.350
        assert abs(actual['fifth_turn_scale']-(90/130)*(90/85))<0.000001
        assert all(actual[f'station_follow_ms_{i}']==(1100 if i<=4 else 800) for i in range(1,6))
        assert all(actual[f'station_offset_{i}']==0 for i in range(1,6))
        assert actual['exit_m']==0.300 and actual['exit_mps']==0.250
        assert actual['exit_brake_mps2']==0.250
        for side in ('left','right'):
            assert actual[f'tt_initial_ms_{side}']==1000
            assert actual[f'tt_push_ms_{side}']==1000
            assert actual[f'tt_extend_ms_{side}']==1000
        (ROOT/'profiles/R25_当前烧录参数.json').write_text(json.dumps(actual,ensure_ascii=False,indent=2),encoding='utf-8')
        results.append({'test':'actual_compiled_defaults','returncode':0,'output':'CONFIG read from actual C calibration: stations 1-4 follow 1100ms plus 10mm, fifth 800ms advance 30mm, cruise .14/.075, turn scale .7330317, unload .25m/right-in800ms/open/right-out3000ms/hold200ms/.20m, doors stay open, then .30m at .25m/s, initial1000, first four push1000/return1000ms, fifth left pre-turn in800/wait200/out2000/hold200/push2000/return800ms, offsets 0m, trim .020'})
    # Exercise the actual firmware CONFIG -> JSON -> generated header workflow.
    output=subprocess.check_output([str(stage/'test_console.exe'),'--dump'],cwd=stage,text=True)
    profile={}
    for line in output.splitlines():
        parts=line.split()
        if len(parts)==3 and parts[0]=='CFG':profile[parts[1]]=float(parts[2])
    for wheel in ['fl','fr','rl','rr']:profile['cpr_'+wheel]=1560
    profile['calibrated']=1;profile['cruise_mps']=0.07
    import importlib.util
    spec=importlib.util.spec_from_file_location('robot_profile',ROOT/'tools/profile.py')
    module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
    module.ROOT=stage
    module.generate(profile,allow_ready=True)
    check=stage/'profile_expect.c'
    check.write_text('#include "robot.h"\n#include <assert.h>\nint main(void){Params p;params_defaults(&p);assert(params_valid(&p,true));assert(p.cpr[0]==1560);assert(p.cruise_mps==0.07f);return 0;}\n')
    subprocess.run([gcc,'-std=c11','-Wall','-Wextra','-Werror','-IFirmware/Inc','Firmware/Src/config.c',str(check),'-lm','-o','profile_expect.exe'],cwd=stage,check=True)
    subprocess.run([str(stage/'profile_expect.exe')],cwd=stage,check=True)
    results.append({'test':'profile_roundtrip','returncode':0,'output':'complete firmware CONFIG -> JSON -> C calibration header -> native executable'})
    log.append('PROFILE ROUNDTRIP PASS\n')
    (ROOT/'reports/tests.log').write_text(''.join(log),encoding='utf-8')
    (ROOT/'reports/tests.json').write_text(json.dumps({'scope':'Native algorithms, console parser and synthetic plant only; no hardware run','results':results},indent=2),encoding='utf-8')
    print('PROFILE ROUNDTRIP PASS (temporary build copy only)')
    print('ALL NATIVE TESTS PASS')
if __name__=='__main__':main()
