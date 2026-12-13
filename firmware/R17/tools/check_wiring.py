"""Cross-check delivered D24A net definitions, MCU source mapping and ST pin data."""
from pathlib import Path
import csv,hashlib,json,re,xml.etree.ElementTree as ET
ROOT=Path(__file__).resolve().parents[1]

def check():
    data=json.loads((ROOT/'docs/R02_接线定义.json').read_text(encoding='utf-8'))
    board=(ROOT/'Firmware/Src/board.c').read_text(encoding='utf-8')
    pins=(ROOT/'Firmware/Inc/board_pins.h').read_text(encoding='utf-8')
    def macro(name):
        return re.search(r'^#define '+name+r' (.+)$',pins,re.M).group(1)
    def numbers(text):return [int(n) for n in re.findall(r'GPIO_PIN_(\d+)',text)]
    assert macro('MOTOR_GPIO')=='GPIOD' and macro('STBY_GPIO')=='GPIOE'
    assert numbers(macro('STBY_PIN'))==[0]
    assert 'gpio(STBY_GPIO,STBY_PIN,' in board
    assert 'gpio(GPIOE,MOTOR_PWM_PINS,' in board
    assert re.search(r'channels\[4\]=\{TIM_CHANNEL_1,TIM_CHANNEL_2,TIM_CHANNEL_3,TIM_CHANNEL_4\}',board)
    pwm=numbers(macro('MOTOR_PWM_PINS'));direction=numbers(macro('MOTOR_DIR_PINS'))
    assert len(pwm)==4 and len(direction)==8
    actual={f'PWM{letter}':'PE'+str(pwm[i]) for i,letter in enumerate('ABCD')}
    for i,letter in enumerate('ABCD'):
        for j in range(2):actual[f'{letter}IN{j+1}']='PD'+str(direction[i*2+j])
    actual['STBY']='PE'+str(numbers(macro('STBY_PIN'))[0])
    wired={r[1]:r[0] for r in data['control']}
    assert actual==wired,('control code/netlist mismatch',actual,wired)
    assert data['common_stby']=='PE0' and data['unused_old_stby']=='PE1'
    # Verify connector numbers also resolve to the same named signals.
    for mcu,signal,chip,ch,header,desc in data['control']:
        connector,n=header.split('.');n=int(n)
        assert data[connector][(n-1)//2][(n-1)%2]==signal
        assert chip in ['U1','U2'] and 1<=ch<=8
    encoder_gpio={}
    for port,bit_expr,af,timer in re.findall(r'gpio\(GPIO([ABC]),(GPIO_PIN_[^,]+),GPIO_MODE_AF_PP,GPIO_PULLUP,GPIO_AF(\d+)_(TIM\d+)\)',board):
        bits=numbers(bit_expr);assert len(bits)==2
        encoder_gpio[timer]=(port,bits,af)
    rows=[]
    def add(pin,signal,function):rows.append({'主控引脚':pin,'芯片功能':signal,'连接用途':function})
    for i,letter in enumerate('ABCD'):
        add(actual['PWM'+letter],f'TIM1_CH{i+1}','D24A.PWM'+letter+' 经U1')
        for j in range(2):add(actual[f'{letter}IN{j+1}'],'GPIO',f'D24A.{letter}IN{j+1} 经U1/U2')
    add('PE0','GPIO','D24A四路公共STBY，经U2，拆除跳线帽')
    for i,wheel in enumerate(['FL','FR','RL','RR']):
        timer=re.search(r'encoder_init\(&encoder\['+wheel+r'\],(TIM\d+)\)',board).group(1)
        port,bits,af=encoder_gpio[timer]
        assert (timer,af) in [('TIM2','1'),('TIM3','2'),('TIM4','2'),('TIM8','3')]
        for j,phase in enumerate('AB'):
            row=data['encoder'][2*i+j];pin=f'P{port}{bits[j]}'
            assert row[0]==f'E{i+1}{phase}' and row[1]==pin and row[3]==wheel
            connector,n=row[2].split('.');n=int(n)
            assert data[connector][(n-1)//2][(n-1)%2]==row[0]
            add(pin,f'{timer}_CH{j+1}',f'{row[0]} 经U3')
    assert macro('GRAY_GPIO')=='GPIOE' and numbers(macro('GRAY_ADDR_PINS'))==[4,5,6]
    assert numbers(macro('GRAY_OUT_PIN'))==[7]
    assert numbers(macro('STOP_PIN'))==[2] and numbers(macro('START_PIN'))==[3]
    assert 'gpio(GPIOD,GPIO_PIN_8|GPIO_PIN_9,GPIO_MODE_AF_PP,GPIO_PULLUP,GPIO_AF7_USART3)' in board
    for i in range(3):add(f'PE{i+4}','GPIO',f'灰度AD{i}，3.3V直连')
    for pin,signal,role in [('PE7','GPIO','灰度OUT经U4'),('PE2','GPIO','停止键'),('PE3','GPIO','启动键'),
          ('PD8','USART3_TX','USB-TTL.RX'),('PD9','USART3_RX','USB-TTL.TX'),
          ('PA13','DEBUG_JTMS-SWDIO','SWDIO'),('PA14','DEBUG_JTCK-SWCLK','SWCLK')]:add(pin,signal,role)
    for pin,channel,role in [
        ('PB8','TIM16_CH1','L298N ENA 右推杆 OUT1/2'),('PB9','TIM17_CH1','L298N ENB 左推杆 OUT3/4'),
        ('PB14','TIM12_CH1','右门 SG90 / OUT1/2'),('PB15','TIM12_CH2','左门 SG90 / OUT3/4'),
        ('PG10','GPIO','IN1'),('PG11','GPIO','IN2'),('PG12','GPIO','IN3'),('PG13','GPIO','IN4')]:
        add(pin,channel,role)
    assert len(rows)==39 and len({r['主控引脚'] for r in rows})==39
    for bits,af in [('8','1_TIM16'),('9','1_TIM17'),('14|GPIO_PIN_15','2_TIM12')]:
        assert 'gpio(GPIOB,GPIO_PIN_'+bits+',GPIO_MODE_AF_PP,GPIO_PULLDOWN,GPIO_AF'+af in board
    assert 'in->ir_mask=0;' in board
    assert 'gpio(GPIOG,0x3c00u,GPIO_MODE_OUTPUT_PP' in board
    # Keep physical left/right selection consistent with the observed mechanism.
    for expression in [
        'if(left>0) set|=GPIO_PIN_12;', 'if(left<0) set|=GPIO_PIN_13;',
        'if(right>0) set|=GPIO_PIN_10;', 'if(right<0) set|=GPIO_PIN_11;',
        'TIM12->CCR1=out->right_us;', 'TIM12->CCR2=out->left_us;',
        'out->right_us ? TIM_CCER_CC1E','out->left_us ? TIM_CCER_CC2E',
        'TIM16->CCR1=right ?', 'TIM17->CCR1=left ?']:
        assert expression in board,expression
    cargo=(ROOT/'Firmware/Inc/cargo.h').read_text(encoding='utf8')
    assert re.search(r'#define LEFT_PUSH_POLARITY\s+1',cargo)
    assert re.search(r'#define RIGHT_PUSH_POLARITY\s+\(-1\)',cargo)
    assert re.search(r'#define TT_INITIAL_MS\s+1800u',cargo)
    assert re.search(r'#define TT_PUSH_MS\s+4100u',cargo)
    assert re.search(r'#define TT_EXTEND_MS\s+2200u',cargo)

    xml=ROOT/'docs/STM32H743ZITx_pin_data.xml'
    tree=ET.parse(xml);ns={'s':'http://dummy.com'}
    checks=[]
    for row in rows:
        pin=row['主控引脚'];signal=row['芯片功能']
        element=next(x for x in tree.findall('s:Pin',ns) if x.get('Name').split(' ')[0]==pin)
        ok=signal=='GPIO' or any(x.get('Name')==signal for x in element.findall('s:Signal',ns))
        checks.append({'pin':pin,'signal':signal,'chip_pad':element.get('Position'),'pass':ok})
        assert ok,(pin,signal)
    (ROOT/'reports').mkdir(exist_ok=True)
    result={'source':'https://github.com/STMicroelectronics/STM32_open_pin_data/blob/master/mcu/STM32H743ZITx.xml',
        'source_sha256':hashlib.sha256(xml.read_bytes()).hexdigest(),'scope':'MCU package alternate functions and firmware/netlist consistency; no physical continuity measurement.',
        'unique_signal_count':len(rows),'net_count':len(data['nets']),'checks':checks,'code_netlist_match':True,
        'stby':'PE0 common; PE1 not configured','hardware_run':False}
    (ROOT/'reports/pin_verification.json').write_text(json.dumps(result,ensure_ascii=False,indent=2),encoding='utf-8')
    with (ROOT/'docs/抓取R17_主控引脚汇总.csv').open('w',encoding='utf-8-sig',newline='') as stream:
        writer=csv.DictWriter(stream,fieldnames=list(rows[0]));writer.writeheader();writer.writerows(rows)
    print('WIRING PASS: 39 unique MCU signals, D24A control/encoder/header mappings and ST package signals')
    return result
if __name__=='__main__':check()
