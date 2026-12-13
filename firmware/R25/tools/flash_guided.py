"""Guided ST-LINK/H743 programming with explicit hardware readiness and readback.
offline never accesses USB. inspect/flash require the target's electrical setup
to have been physically confirmed by the operator. No read-protection removal.
"""
from pathlib import Path
from datetime import datetime,timezone,timedelta
import argparse,hashlib,json,logging,struct,sys,time

ROOT=Path(__file__).resolve().parents[1]
STEM='h743_cargo_r25'
TZ=timezone(timedelta(hours=8))

def now():return datetime.now(TZ)
def digest(path):return hashlib.sha256(path.read_bytes()).hexdigest()

def offline():
    from intelhex import IntelHex
    manifest=json.loads((ROOT/'reports/build_manifest.json').read_text(encoding='utf-8'))
    for name,expected in manifest['source_sha256'].items():
        if digest(ROOT/name)!=expected:raise RuntimeError('Source changed; build first: '+name)
    for name,expected in manifest['artifacts'].items():
        if digest(ROOT/'build'/name)!=expected:raise RuntimeError('Artifact hash mismatch: '+name)
    image=ROOT/'build'/(STEM+'.hex')
    if image.name not in manifest['artifacts']:raise RuntimeError('HEX not in build manifest')
    ih=IntelHex(str(image))
    if ih.minaddr()!=0x08000000 or ih.maxaddr()>=0x08200000:
        raise RuntimeError('Image is not located in 2 MiB internal Flash')
    raw=bytes(ih.tobinarray(start=0x08000000,size=8))
    if int.from_bytes(raw[:4],'little')!=0x20020000:raise RuntimeError('Invalid initial stack pointer')
    reset=int.from_bytes(raw[4:],'little')
    if not(reset&1 and 0x08000000<=reset<0x08200000):raise RuntimeError('Invalid reset vector')
    print('OFFLINE PASS',image,flush=True)
    return image,ih

def compare_image(target,ih):
    count=0
    for start,end in ih.segments():
        for addr in range(start,end,4096):
            n=min(4096,end-addr)
            expected=bytes(ih.tobinarray(start=addr,size=n))
            actual=bytes(target.read_memory_block8(addr,n))
            if expected!=actual:
                offset=next((i for i,(a,b) in enumerate(zip(expected,actual)) if a!=b),0)
                raise RuntimeError('Readback mismatch at 0x%08X'%(addr+offset))
            count+=n
    return count

def runtime_layout():
    """Use the exact ELF's DWARF offsets instead of guessing C struct layout."""
    from elftools.elf.elffile import ELFFile
    types={}
    with (ROOT/'build'/(STEM+'.elf')).open('rb') as stream:
        elf=ELFFile(stream)
        symbols={s.name:s['st_value'] for s in elf.get_section_by_name('.symtab').iter_symbols()}
        for cu in elf.get_dwarf_info().iter_CUs():
            for die in cu.iter_DIEs():
                name=die.attributes.get('DW_AT_name')
                if die.tag!='DW_TAG_typedef' or not name or name.value not in [b'Robot',b'Params']:continue
                typ=die.get_DIE_from_attribute('DW_AT_type')
                members={}
                for member in typ.iter_children():
                    if member.tag!='DW_TAG_member':continue
                    field=member.attributes['DW_AT_name'].value.decode()
                    value_type=member.get_DIE_from_attribute('DW_AT_type')
                    while 'DW_AT_byte_size' not in value_type.attributes and 'DW_AT_type' in value_type.attributes:
                        value_type=value_type.get_DIE_from_attribute('DW_AT_type')
                    members[field]={'offset':member.attributes['DW_AT_data_member_location'].value,
                                    'size':value_type.attributes.get('DW_AT_byte_size').value if 'DW_AT_byte_size' in value_type.attributes else None}
                types[name.value.decode()]=members
    for symbol in ['uwTick','robot']:
        if symbol not in symbols:raise RuntimeError('Runtime symbol missing: '+symbol)
    return symbols,types

def boot_check(target):
    symbols,types=runtime_layout()
    robot_base=symbols['robot'];params=types['Params'];robot=types['Robot']
    def field(base,info):return int.from_bytes(bytes(target.read_memory_block8(base+info['offset'],info['size'])),'little')
    target.resume();time.sleep(0.20);target.halt()
    first=target.read32(symbols['uwTick'])
    pc=target.read_core_register('pc')
    target.resume();time.sleep(0.15);target.halt()
    second=target.read32(symbols['uwTick'])
    state=field(robot_base,robot['state']);fault=field(robot_base,robot['fault'])
    params_base=robot_base+robot['p']['offset']
    calibrated=field(params_base,params['calibrated'])
    cpr=struct.unpack('<4f',bytes(target.read_memory_block8(params_base+params['cpr']['offset'],16)))
    result={'tick_before':first,'tick_after':second,'sampled_pc':hex(pc),
            'state':state,'fault':fault,'calibrated':calibrated,'wheel_cpr':list(cpr),
            'evidence':'SWD runtime memory inspected using matching ELF symbols/DWARF; no UART adapter required'}
    if not(0<((second-first)&0xffffffff)<2000):raise RuntimeError('Application tick did not advance normally')
    if state!=0 or fault!=0:raise RuntimeError('Application is not fault-free IDLE: state=%d fault=%d'%(state,fault))
    print('BOOT CHECK PASS:',json.dumps(result),flush=True)
    target.resume()
    return result

def operate(args):
    image,ih=offline()
    if args.mode=='offline':return
    if not args.hardware_ready:raise RuntimeError('Physical wiring/power/motor isolation must be confirmed first')
    from pyocd.core.helpers import ConnectHelper
    from pyocd.flash.file_programmer import FileProgrammer
    found=ConnectHelper.get_all_connected_probes(blocking=False)
    if len(found)!=1:raise RuntimeError('Exactly one intended ST-LINK must be present')
    probe=found[0]
    if 'stlink' not in type(probe).__name__.lower():raise RuntimeError('Expected ST-LINK probe: '+type(probe).__name__)
    if probe.unique_id!=args.probe_id:raise RuntimeError('Probe ID does not match selected robot probe')
    folder=ROOT/'reports/抓取固件烧录记录';folder.mkdir(parents=True,exist_ok=True)
    stamp=now().strftime('%Y%m%d_%H%M%S_%f')
    record={'time':now().isoformat(),'mode':args.mode,'probe':probe.unique_id,
            'frequency_hz':args.frequency,'project':str(ROOT),'image_sha256':digest(image),
            'auto_unlock':False,'success':False,'flash_written':False}
    session=ConnectHelper.session_with_chosen_probe(unique_id=probe.unique_id,blocking=False,
        auto_open=True,options={'target_override':'stm32h743xx','frequency':args.frequency,
        'connect_mode':'halt','resume_on_disconnect':False,'auto_unlock':False,'chip_erase':'sector',
        'cache.enable_memory':False,'cache.enable_register':False})
    try:
        with session:
            target=session.target
            try:
                target.halt()
                # Halt does not stop peripheral PWM: disable the outputs first.
                target.write32(0x40014434,0)
                target.write32(0x40014834,0)
                target.write32(0x58021818,0x3c00 << 16)
                target.write32(0x58021018,1 << 16)
                target.write32(0x40001820,0)
                target.flush()
                # Freeze IWDG1 while the target is halted for backup/programming.
                freeze_reg=0x5C001054
                saved_freeze=target.read32(freeze_reg)
                target.write32(freeze_reg,saved_freeze | (1 << 18))
                target.flush()
                if target.is_locked():raise RuntimeError('Read protection detected. No automatic unlock or erase.')
                device=target.read32(0x5C001000);cpuid=target.read32(0xE000ED00)
                flash_kib=target.read16(0x1FF1E880)
                record.update(device_idcode=hex(device),cpuid=hex(cpuid),flash_kib=flash_kib)
                print('TARGET: IDCODE=0x%08X CPUID=0x%08X Flash=%d KiB'%(device,cpuid,flash_kib),flush=True)
                if (device&0xfff)!=0x450 or ((cpuid>>4)&0xfff)!=0xc27 or flash_kib!=2048:
                    raise RuntimeError('Target family/core/capacity mismatch. Do not program.')
                print('TARGET CHECK PASS',flush=True)
                if args.mode=='boot':
                    record['runtime']=boot_check(target)
                    record.update(success=True,cpu_resumed=True)
                    return
                if args.mode=='inspect':
                    record.update(success=True,cpu_left_halted=True)
                    print('INSPECT PASS: Flash unchanged, CPU halted',flush=True)
                    return
                if args.mode=='flash':
                    # This image occupies only the first 128 KiB sector. Backup
                    # all sectors touched by the HEX, before any programming.
                    touched=sorted({base for start,end in ih.segments()
                        for base in range(start//0x20000*0x20000,((end-1)//0x20000+1)*0x20000,0x20000)})
                    backups=[]
                    for base in touched:
                        data=bytearray()
                        for addr in range(base,base+0x20000,4096):
                            data.extend(target.read_memory_block8(addr,4096))
                        backup=folder/(stamp+'_before_0x%08X.bin'%base)
                        backup.write_bytes(data)
                        backups.append({'address':hex(base),'path':str(backup),'sha256':digest(backup)})
                    record['backups']=backups
                    print('BACKUP PASS:',len(backups),'Flash sector(s)',flush=True)
                    FileProgrammer(session,chip_erase='sector',trust_crc=False,
                                   keep_unwritten=True).program(str(image),file_format='hex')
                    record['flash_written']=True
                    target.halt()
                record['verified_hex_bytes']=compare_image(target,ih)
                print('READBACK PASS:',record['verified_hex_bytes'],'explicit HEX bytes',flush=True)
                if args.leave_halted:
                    if target.get_state() != target.State.HALTED:
                        raise RuntimeError('Expected target to be halted after flash readback')
                    record.update(cpu_left_halted=True,reset_requested=False)
                else:
                    target.write32(freeze_reg,saved_freeze)
                    target.reset()
                    record.update(reset_requested=True)
                record.update(success=True)
                print('FLASH PASS' if args.mode=='flash' else 'VERIFY PASS',flush=True)
            except Exception:
                try:target.halt()
                except Exception:pass
                raise
    except Exception as error:
        record['error']=str(error)
        print('STOP:',error,flush=True)
        raise
    finally:
        record['finished']=now().isoformat()
        log=folder/(stamp+'_'+args.mode+'.json')
        log.write_text(json.dumps(record,ensure_ascii=False,indent=2),encoding='utf-8')
        print('RECORD:',log,flush=True)

def self_test():
    from intelhex import IntelHex
    ih=IntelHex()
    for n in range(4500):ih[0x08000000+n]=n&255
    ih[0x08010000]=25
    class Fake:
        def __init__(self,corrupt=False):self.corrupt=corrupt
        def read_memory_block8(self,addr,n):
            data=list(ih.tobinarray(start=addr,size=n))
            if self.corrupt and addr==0x08001000:data[0]^=1
            return data
    assert compare_image(Fake(),ih)==4501
    try:compare_image(Fake(True),ih)
    except RuntimeError:pass
    else:raise AssertionError('Mismatch was accepted')
    offline()
    symbols,types=runtime_layout()
    assert symbols['robot']>=0x20000000 and types['Robot']['state']['size']>0
    assert types['Params']['cpr']['offset']>0
    print('SELF TEST PASS (no USB or target access)')

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('mode',choices=['offline','inspect','flash','verify','boot','self-test'])
    p.add_argument('--hardware-ready',action='store_true')
    p.add_argument('--leave-halted',action='store_true',help='Leave the CPU halted after verified programming')
    p.add_argument('--probe-id',help='ST-LINK serial for hardware operations')
    p.add_argument('--frequency',type=int,default=100000)
    args=p.parse_args()
    if args.leave_halted and args.mode != 'flash':p.error('--leave-halted is for flash mode')
    logging.basicConfig(level=logging.INFO,format='%(levelname)s: %(message)s')
    try:
        if args.mode=='self-test':self_test()
        else:operate(args)
    except (Exception,KeyboardInterrupt) as error:
        print('OPERATION FAILED:',error,file=sys.stderr);sys.exit(1)
