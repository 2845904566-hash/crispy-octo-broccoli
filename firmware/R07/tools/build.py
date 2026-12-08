"""Build a complete Cortex-M7 ELF/HEX/BIN, with matched bundled ST sources.
An ASCII staging directory avoids Windows GCC problems with Chinese paths.
"""
from pathlib import Path
import concurrent.futures,hashlib,json,os,shutil,subprocess,sys,time
ROOT=Path(__file__).resolve().parents[1]
TOOLS=Path(os.environ.get('H743_TOOLS',r'C:/Users/Public/RobotTools/H743'))
def build():
    gcc=TOOLS/'bin/arm-none-eabi-gcc.exe'
    if not gcc.exists():raise SystemExit('ARM compiler missing. Run setup_tools.ps1 first.')
    tag=hashlib.sha256(str(ROOT).encode()).hexdigest()[:10]
    stage=Path(os.environ.get('PUBLIC',r'C:/Users/Public'))/'RobotBuild'/('H743_'+tag)
    stage.mkdir(parents=True,exist_ok=True)
    for folder in ['Firmware','Drivers']:
        shutil.copytree(ROOT/folder,stage/folder,dirs_exist_ok=True)
    builddir=stage/'build';builddir.mkdir(exist_ok=True)
    inc=['Firmware/Inc','Drivers/CMSIS/Include','Drivers/CMSIS/Device/ST/STM32H7xx/Include',
         'Drivers/STM32H7xx_HAL_Driver/Inc']
    flags=['-mcpu=cortex-m7','-mthumb','-mfpu=fpv5-d16','-mfloat-abi=hard','-Os','-g3',
           '-ffunction-sections','-fdata-sections','-fno-common','-DSTM32H743xx','-DUSE_HAL_DRIVER',
           '-DUSE_PWR_LDO_SUPPLY','-DUSER_VECT_TAB_ADDRESS']+['-I'+x for x in inc]
    sources=sorted(stage.glob('Firmware/Src/*.c'))+sorted(stage.glob('Drivers/STM32H7xx_HAL_Driver/Src/*.c'))
    sources+=[stage/'Firmware/startup_stm32h743xx.s']
    commands=[];objects=[]
    for p in sources:
        relative=p.relative_to(stage).as_posix();obj='build/'+relative.replace('/','_')+'.o';objects.append(obj)
        cmd=[str(gcc),*flags,'-c',relative,'-o',obj]
        if p.suffix=='.c':
            cmd+=['-std=c11','-Wall','-Wextra']
            if p.name not in ['system_stm32h7xx.c'] and 'Drivers' not in p.parts:cmd+=['-Werror','-Wshadow','-Wformat=2']
        else:cmd.insert(1,'assembler-with-cpp');cmd.insert(1,'-x')
        commands.append(cmd)
    def run(cmd):
        result=subprocess.run(cmd,cwd=stage,text=True,capture_output=True)
        return result.returncode,result.stdout+result.stderr
    logs=[];failed=False
    with concurrent.futures.ThreadPoolExecutor(max_workers=6) as pool:
        for rc,output in pool.map(run,commands):
            if output:print(output,end='');logs.append(output)
            failed|=rc!=0
    (ROOT/'reports').mkdir(exist_ok=True)
    if failed:
        (ROOT/'reports/build.log').write_text(''.join(logs),encoding='utf-8')
        raise SystemExit('Compile failed; see reports/build.log')
    elf='build/h743_cargo_r07.elf'
    link=[str(gcc),*flags,'-nostartfiles','--specs=nano.specs','--specs=nosys.specs',
          '-TFirmware/STM32H743ZITX_FLASH.ld','-Wl,--gc-sections,-Map=build/h743_cargo_r07.map',
          '-Wl,--print-memory-usage','-Wl,--fatal-warnings','-Wl,-u,_printf_float',*objects,'-Wl,--start-group','-lc','-lm','-lnosys',
          '-Wl,--end-group','-o',elf]
    rc,output=run(link);print(output);logs.append(output)
    if rc:raise SystemExit('Link failed')
    for kind,ext in [('ihex','hex'),('binary','bin')]:
        subprocess.run([str(TOOLS/'bin/arm-none-eabi-objcopy.exe'),'-O',kind,elf,f'build/h743_cargo_r07.{ext}'],cwd=stage,check=True)
    size=subprocess.check_output([str(TOOLS/'bin/arm-none-eabi-size.exe'),elf],cwd=stage,text=True)
    print(size);logs.append(size)
    out=ROOT/'build';out.mkdir(exist_ok=True)
    for ext in ['elf','hex','bin','map']:shutil.copy2(builddir/f'h743_cargo_r07.{ext}',out)
    version=subprocess.check_output([str(gcc),'--version'],text=True).splitlines()[0]
    (ROOT/'reports/build.log').write_text(version+'\n'+''.join(logs),encoding='utf-8')
    manifest={'compiler':version,'target':'STM32H743ZIT6','build_date':time.strftime('%Y-%m-%d'),
              'hardware_tested':False,'artifacts':{},'source_sha256':{}}
    for folder in ['Firmware','Drivers']:
        for p in sorted((ROOT/folder).rglob('*')):
            if p.is_file() and p.suffix.lower() in ['.c','.h','.s','.ld']:
                manifest['source_sha256'][p.relative_to(ROOT).as_posix()]=hashlib.sha256(p.read_bytes()).hexdigest()
    for p in sorted(out.glob('h743_cargo_r07.*')):manifest['artifacts'][p.name]=hashlib.sha256(p.read_bytes()).hexdigest()
    (ROOT/'reports/build_manifest.json').write_text(json.dumps(manifest,indent=2),encoding='utf-8')
    print('BUILD PASS:',out)
if __name__=='__main__':build()
