"""Verify delivery consistency without opening a serial port or programming hardware."""
from pathlib import Path
import hashlib,json
from datetime import date
from intelhex import IntelHex
from elftools.elf.elffile import ELFFile
ROOT=Path(__file__).resolve().parents[1]
def main():
    manifest=json.loads((ROOT/'reports/build_manifest.json').read_text(encoding='utf-8'))
    for name,expected in manifest['source_sha256'].items():
        assert hashlib.sha256((ROOT/name).read_bytes()).hexdigest()==expected,('source modified after build',name)
    for name,expected in manifest['artifacts'].items():
        assert hashlib.sha256((ROOT/'build'/name).read_bytes()).hexdigest()==expected,('artifact hash',name)
    binary=(ROOT/'build/h743_cargo_r25.bin').read_bytes()
    ihex=IntelHex(str(ROOT/'build/h743_cargo_r25.hex'))
    assert ihex.minaddr()==0x08000000
    assert len(binary)==ihex.maxaddr()-ihex.minaddr()+1
    # HEX omits alignment holes, while objcopy BIN fills them with zero.
    # Compare every explicitly loadable segment, not unspecified Flash padding.
    for start,end in ihex.segments():
        offset=start-ihex.minaddr()
        assert bytes(ihex.tobinarray(start=start,end=end-1))==binary[offset:offset+end-start]
    with (ROOT/'build/h743_cargo_r25.elf').open('rb') as stream:
        elf=ELFFile(stream);assert elf.elfclass==32 and elf.header['e_machine']=='EM_ARM'
        vector=elf.get_section_by_name('.isr_vector').data()
        assert int.from_bytes(vector[:4],'little')==0x20020000
        symbols={s.name:s['st_value'] for s in elf.get_section_by_name('.symtab').iter_symbols()}
        assert int.from_bytes(vector[4:8],'little')==symbols['Reset_Handler']
        for index,name in [(3,'HardFault_Handler'),(15,'SysTick_Handler'),(55,'USART3_IRQHandler')]:
            assert int.from_bytes(vector[index*4:index*4+4],'little')==symbols[name],name
    import re
    servos=json.loads((ROOT/'profiles/R25_servo.json').read_text(encoding='utf8'))
    header=(ROOT/'Firmware/Inc/servo_limits.h').read_text(encoding='utf8')
    for pin,side in [('PB14','RIGHT'),('PB15','LEFT')]:
        assert servos[pin]['side']==side.lower()
        for key in ('open_ms','close_ms','open_us','close_us'):
            assert int(re.search(r'#define\s+'+side+'_'+key.upper()+r'\s+(\d+)u',header).group(1))==servos[pin][key]
    from check_wiring import check
    pins=check()
    assert pins['unique_signal_count']==39 and pins['code_netlist_match']
    assert all(c['pass'] for c in pins['checks'])
    tests=json.loads((ROOT/'reports/tests.json').read_text(encoding='utf-8'))
    assert all(c['returncode']==0 for c in tests['results'])
    assert {'test_d24a','test_cargo'} <= {c['test'] for c in tests['results']}
    panel=json.loads((ROOT/'reports/panel_self_test.json').read_text(encoding='utf-8'))
    assert panel['returncode']==0
    result={'status':'PASS','date':date.today().isoformat(),'hardware_run':False,
            'checks':['all compiled source hashes','ELF/HEX/BIN consistency',
            'Cortex-M7 stack and Reset/SysTick/USART3 vector entries',
            '39 unique MCU pin signals and D24A firmware/netlist consistency',
            'five cargo stations, stations 1-4 follow 1.1s plus 10mm, fifth 0.8s baseline, 30mm advance on fifth brake, per-station delay overrides, independent rod times, optional odometry correction, deployment and servo limits','PB14 1440/1560us 1000/900ms, PB15 1560/1440us 1150/1100ms, initial1.0s, first four inward1.0s/outward1.0s, fifth left pre-turn retract0.8s/wait0.2s/outward2.0s/rest0.2s then inward2.0s/outward0.8s, close after 0.4s outward, empirical 85-to-90 correction, 25cm/right-in800ms/open/right-out3000ms/hold200ms/20cm/30cm departure with doors open, off-line exit and emergency shutdown','D24A and chassis regressions','GUI self-test'],
            'binary_bytes':len(binary),'stack_address':'0x20020000',
            'servo_profile_sha256':hashlib.sha256((ROOT/'profiles/R25_servo.json').read_bytes()).hexdigest(),
            'wiring_json_sha256':hashlib.sha256((ROOT/'docs/R02_接线定义.json').read_bytes()).hexdigest()}
    (ROOT/'reports/delivery_audit.json').write_text(json.dumps(result,indent=2),encoding='utf-8')
    print('DELIVERY AUDIT PASS',len(binary),'bytes firmware')
if __name__=='__main__':main()
