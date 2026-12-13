"""Local Tk panel: explicit motion commands, calibration capture and CSV logs.
No serial connection is opened until the user selects a port and presses Connect.
"""
from pathlib import Path
import csv,datetime,json,queue,subprocess,sys,threading,time
import tkinter as tk
from tkinter import ttk,filedialog,messagebox
import serial
from serial.tools import list_ports
from profile import generate
ROOT=Path(__file__).resolve().parents[1]
SCHEMA=json.loads((ROOT/'tools/param_schema.json').read_text(encoding='utf-8'))
HEADER=['type','ms','state','fault','black_mask','error_m','distance_m','yaw_rad','markers',
        'speed_fl','speed_fr','speed_rl','speed_rr','duty_fl','duty_fr','duty_rl','duty_rr',
        'count_fl','count_fr','count_rl','count_rr']
def telemetry(line):
    cells=line.split(',')
    if len(cells)!=len(HEADER) or cells[0]!='T':return None
    try:
        int(cells[1]);int(cells[4],16);int(cells[8])
        for i in [5,6,7,*range(9,21)]:float(cells[i])
    except ValueError:return None
    return dict(zip(HEADER,cells))

LABELS={
 'wheel_diameter_m':'轮径/m','wheelbase_m':'前后轴距/m','track_m':'左右轮心距/m',
 'sensor_pitch_m':'探头间距/m','cruise_mps':'直线速度 m/s','curve_mps':'弯道/横线速度 m/s',
 'speed_kp':'轮速 P','speed_ki':'轮速 I','duty_limit':'PWM 上限 0~1',
 'track_mode':'循迹模式 1横移/0转向','lateral_kp':'横移 P','lateral_kd':'横移 D',
 'steer_kp':'转向 P','steer_kd':'转向 D','gray_black_level':'黑线有效电平 0/1',
 'gray_reverse':'探头顺序反转 0/1','finish_after_markers':'结束标记计数 0禁用/默认5',
 'finish_offset_m':'结束触发后前进/m','stop_at_markers':'中间站停车 0关/1开',
 'station_pause_ms':'中间站停留/ms，0为手动继续','yaw_kd':'航向阻尼','forward_yaw_trim':'前进转向微调（正值向左）'}

for i in range(1,6): LABELS[f'station_follow_ms_{i}']=f'第{i}站横线后循迹时间/ms'
for key,title in [('initial','上电首次展开'),('push','向内推料'),('extend','推后重新展开')]:
    for side,title_side in [('left','左杆 OUT3/4'),('right','右杆 OUT1/2')]:
        LABELS[f'tt_{key}_ms_{side}']=f'{title_side} {title}/ms'

LABELS.update({'first4_extra_m':'前四站定时循迹后再走/m（0 取消距离补偿）','fifth_advance_m':'第五站转弯提前量/m（0 为原时序）','station_follow_ms_5':'第五站提前修正前的循迹时间/ms','station_offset_5':'第五站转弯后前移/m','fifth_seek_m':'旧版保留值（当前不参与定位）','fifth_turn_scale':'第五站转角系数（新系数=旧系数×90/实测角度）','fifth_turn_max_rps':'第五站最大编码器角速度/rad/s','drop_mps':'最终前行和左移目标速度/m/s'})

LABELS.update({'exit_m':'卸货后最终前行/m','exit_mps':'最后一段目标速度/m/s','exit_brake_mps2':'最后一段减速度/m/s²'})

class Panel:
    def __init__(self,root):
        self.root=root;self.ser=None;self.buffer=bytearray();self.commands=queue.Queue()
        self.next_send=0;self.profile={};self.pending_save=False;self.log_file=None;self.log_writer=None
        self.messages=queue.Queue();self.busy=False
        root.title('五站推杆抓取 R24 · H743 调试面板');root.geometry('1120x850');root.minsize(1000,740)
        style=ttk.Style();style.theme_use('clam')
        style.configure('.',font=('Microsoft YaHei UI',10))
        outer=ttk.Frame(root,padding=14);outer.pack(fill='both',expand=True)
        ttk.Label(outer,text='循迹小车 H743',font=('Microsoft YaHei UI',20,'bold')).pack(anchor='w')
        ttk.Label(outer,text='R24 上电等待 3 秒自动展开。左杆 OUT3/4 配 PB15，右杆 OUT1/2 配 PB14。').pack(anchor='w',pady=(2,10))
        bar=ttk.Frame(outer);bar.pack(fill='x')
        self.port=ttk.Combobox(bar,width=15,state='readonly');self.port.pack(side='left')
        ttk.Button(bar,text='刷新串口',command=self.refresh_ports).pack(side='left',padx=5)
        ttk.Button(bar,text='连接 / 断开',command=self.connect).pack(side='left')
        self.connection=ttk.Label(bar,text='未连接');self.connection.pack(side='left',padx=12)
        ttk.Button(bar,text='打开使用说明',command=self.open_guide).pack(side='right')
        actions=ttk.Frame(outer);actions.pack(fill='x',pady=10)
        for text,cmd in [('启动循迹','run'),('停车 / 清故障','stop'),('标定完成（ready）','ready'),
                         ('查询状态','status'),('读取参数','config'),('计数清零','zero'),('抓取状态','cargo')]:
            ttk.Button(actions,text=text,command=lambda c=cmd:self.send(c)).pack(side='left',padx=(0,5))
        self.status=ttk.Label(outer,text='状态：等待连接',font=('Microsoft YaHei UI',12,'bold'))
        self.status.pack(anchor='w')
        self.canvas=tk.Canvas(outer,height=60,background='#f1f5f9',highlightthickness=0)
        self.canvas.pack(fill='x',pady=8)
        self.circles=[]
        for i in range(8):
            x=38+i*65
            self.circles.append(self.canvas.create_oval(x,9,x+26,35,fill='white',outline='#64748b'))
            self.canvas.create_text(x+13,48,text=f'{i+1}',font=('Microsoft YaHei UI',9))
        self.canvas.create_text(650,25,text='左侧 ← 探头排列 → 右侧\n黑色表示检测到黑线',anchor='w',font=('Microsoft YaHei UI',10))
        self.counts=ttk.Label(outer,text='原始计数 FL / FR / RL / RR：-- / -- / -- / --')
        self.counts.pack(anchor='w')
        tabs=ttk.Notebook(outer);tabs.pack(fill='both',expand=True,pady=(8,0))
        config=ttk.Frame(tabs,padding=8);tabs.add(config,text='参数与标定')
        testing=ttk.Frame(tabs,padding=10);tabs.add(testing,text='架空测试与基本运动')
        log=ttk.Frame(tabs,padding=8);tabs.add(log,text='串口日志')
        self.tree=ttk.Treeview(config,columns=('label','value'),show='headings',height=12)
        self.tree.heading('label',text='参数（选中后在下方修改）');self.tree.heading('value',text='当前值')
        self.tree.column('label',width=680);self.tree.column('value',width=180)
        scroll=ttk.Scrollbar(config,orient='vertical',command=self.tree.yview);self.tree.configure(yscrollcommand=scroll.set)
        scroll.pack(side='right',fill='y');self.tree.pack(fill='both',expand=True)
        self.tree.bind('<<TreeviewSelect>>',self.select_setting)
        edit=ttk.Frame(config);edit.pack(fill='x',pady=8)
        self.setting=ttk.Combobox(edit,values=[s['key'] for s in SCHEMA],width=27,state='readonly');self.setting.pack(side='left')
        self.value=ttk.Entry(edit,width=15);self.value.pack(side='left',padx=7)
        ttk.Button(edit,text='设置（先停车）',command=self.set_value).pack(side='left')
        ttk.Button(edit,text='保存当前标定 JSON',command=self.capture_profile).pack(side='left',padx=7)
        ttk.Button(edit,text='将标定写入工程并编译',command=self.export_profile).pack(side='left')
        ttk.Label(config,text='在线修改仅保存在 RAM；保存 JSON 后可重新应用。写入工程并编译后，再烧录可在断电后保留。\n修改串口引脚需编辑 board.c 与接线表；不要只改表格。',wraplength=980).pack(anchor='w')
        ttk.Label(testing,text='单轮测试不要求先填 CPR，必须先架空；正占空比应使对应轮子朝“车辆前进”方向转动。',wraplength=980).pack(anchor='w',pady=8)
        single=ttk.Frame(testing);single.pack(anchor='w',pady=8)
        self.wheel=ttk.Combobox(single,values=['FL','FR','RL','RR'],width=6,state='readonly');self.wheel.set('FL');self.wheel.pack(side='left')
        ttk.Label(single,text='占空比').pack(side='left',padx=6);self.duty=ttk.Entry(single,width=8);self.duty.insert(0,'0.15');self.duty.pack(side='left')
        ttk.Label(single,text='时长/ms').pack(side='left',padx=6);self.duration=ttk.Entry(single,width=8);self.duration.insert(0,'500');self.duration.pack(side='left')
        ttk.Button(single,text='执行单轮测试',command=lambda:self.send(f'test {self.wheel.get()} {self.duty.get()} {self.duration.get()}')).pack(side='left',padx=10)
        ttk.Label(testing,text='以下动作需要完成四轮 CPR 和方向标定，并发送 ready；每次动作最长1秒，结束后自动停止。').pack(anchor='w',pady=12)
        motion=ttk.Frame(testing);motion.pack(anchor='w')
        for text,cmd in [('前进','drive 0.05 0 0 1000'),('后退','drive -0.05 0 0 1000'),
                         ('左移','drive 0 0.05 0 1000'),('右移','drive 0 -0.05 0 1000'),
                         ('逆时针','drive 0 0 0.3 1000'),('顺时针','drive 0 0 -0.3 1000')]:
            ttk.Button(motion,text=text,command=lambda c=cmd:self.send(c)).pack(side='left',padx=4)
        ttk.Button(testing,text='从 JSON 应用一套标定（先停车）',command=self.apply_profile).pack(anchor='w',pady=20)
        self.text=tk.Text(log,height=15,font=('Consolas',10),wrap='none');self.text.pack(fill='both',expand=True)
        raw=ttk.Frame(log);raw.pack(fill='x',pady=6);self.raw=ttk.Entry(raw);self.raw.pack(side='left',fill='x',expand=True)
        self.raw.bind('<Return>',lambda event:self.raw_send())
        ttk.Button(raw,text='发送命令',command=self.raw_send).pack(side='left',padx=6)
        ttk.Label(log,text='每次连接自动保存遥测 CSV 和完整串口文本到 logs 文件夹。').pack(anchor='w')
        self.refresh_ports();root.protocol('WM_DELETE_WINDOW',self.close);root.after(25,self.poll)
    def open_guide(self):
        import os;os.startfile(ROOT/'先读我.html')
    def refresh_ports(self):
        ports=[p.device for p in list_ports.comports()];self.port['values']=ports
        if ports and self.port.get() not in ports:self.port.set(ports[0])
    def connect(self):
        if self.ser:self.disconnect();return
        if not self.port.get():messagebox.showinfo('选择串口','请先选择 USB 转 TTL 所在串口。');return
        try:
            self.ser=serial.Serial(self.port.get(),115200,timeout=0,write_timeout=0.2)
            self.buffer.clear();self.profile.clear()
            while not self.commands.empty():self.commands.get_nowait()
            stamp=datetime.datetime.now().strftime('%Y%m%d_%H%M%S');(ROOT/'logs').mkdir(exist_ok=True)
            self.log_file=(ROOT/f'logs/{stamp}_serial.txt').open('w',encoding='utf-8',buffering=1)
            self.csv_file=(ROOT/f'logs/{stamp}_telemetry.csv').open('w',newline='',encoding='utf-8-sig')
            self.log_writer=csv.writer(self.csv_file);self.log_writer.writerow(HEADER)
            self.connection.configure(text=f'已连接 {self.port.get()} · 115200 8N1')
            self.send('stop');self.send('telemetry 1');self.send('config')
        except Exception as exc:
            self.disconnect();messagebox.showerror('连接失败',str(exc))
    def disconnect(self):
        if self.ser:
            try:self.ser.write(b'stop\n');self.ser.flush()
            except (OSError,serial.SerialException):pass
            self.ser.close();self.ser=None
        while not self.commands.empty():self.commands.get_nowait()
        if self.log_file:self.log_file.close();self.log_file=None
        if self.log_writer:self.csv_file.close();self.log_writer=None
        self.connection.configure(text='未连接');self.status.configure(text='状态：已断开')
    def send(self,cmd):
        if not self.ser:messagebox.showinfo('尚未连接','先选择串口并连接。');return
        try:data=cmd.strip().encode('ascii')
        except UnicodeEncodeError:messagebox.showerror('命令错误','参数名称和数值请使用英文与数字。');return
        if not data or len(data)>126 or b'\n' in data or b'\r' in data:return
        if cmd.strip()=='stop':
            while not self.commands.empty():self.commands.get_nowait()
            try:self.ser.write(b'stop\n')
            except (OSError,serial.SerialException):self.disconnect()
        else:self.commands.put(data+b'\n')
    def raw_send(self):
        self.send(self.raw.get());self.raw.delete(0,'end')
    def select_setting(self,event=None):
        items=self.tree.selection()
        if items:
            key=items[0]
            if key=='calibrated':return
            self.setting.set(key);self.value.delete(0,'end');self.value.insert(0,str(self.profile[key]))
    def set_value(self):
        if self.setting.get():self.send(f'set {self.setting.get()} {self.value.get()}');self.send('config')
    def capture_profile(self):
        if not self.ser:return
        self.pending_save=True;self.profile.clear();self.send('config')
    def save_captured(self):
        filename=filedialog.asksaveasfilename(initialdir=ROOT/'profiles',initialfile='calibrated.json',defaultextension='.json',filetypes=[('JSON','*.json')])
        if filename:Path(filename).write_text(json.dumps(self.profile,ensure_ascii=False,indent=2),encoding='utf-8')
    def apply_profile(self):
        if not self.ser:return
        name=filedialog.askopenfilename(initialdir=ROOT/'profiles',filetypes=[('JSON','*.json')])
        if not name:return
        try:
            values=json.loads(Path(name).read_text(encoding='utf-8'))
            known={s['key'] for s in SCHEMA}
            if not set(values)<=known|{'calibrated'}:raise ValueError('存在未知参数')
            self.send('stop')
            # Curve speed <= cruise speed: apply cruise up first, curve down first.
            keys=[s['key'] for s in SCHEMA if s['key'] not in ['cruise_mps','curve_mps']]
            if 'curve_mps' in values:self.send('set curve_mps 0.02')
            if 'cruise_mps' in values:self.send('set cruise_mps '+str(values['cruise_mps']))
            if 'curve_mps' in values:self.send('set curve_mps '+str(values['curve_mps']))
            for key in keys:
                if key in values:self.send(f'set {key} {values[key]}')
            if values.get('calibrated')==1:self.send('ready')
            self.send('config')
        except Exception as exc:messagebox.showerror('应用失败',str(exc))
    def export_profile(self):
        if self.busy:return
        name=filedialog.askopenfilename(initialdir=ROOT/'profiles',filetypes=[('JSON','*.json')])
        if not name:return
        try:
            values=json.loads(Path(name).read_text(encoding='utf-8'))
            header=ROOT/'Firmware/Inc/calibration.h'
            old=header.read_text(encoding='utf-8')
            generate(values,allow_ready=True)
            header.with_suffix('.h.bak').write_text(old,encoding='utf-8')
        except Exception as exc:messagebox.showerror('无法写入标定',str(exc));return
        self.busy=True;self.status.configure(text='状态：正在编译标定固件')
        def job():
            p=subprocess.run([sys.executable,str(ROOT/'tools/build.py')],capture_output=True,text=True,encoding='utf-8',errors='replace')
            self.messages.put(('build',p.returncode,p.stdout+p.stderr))
        threading.Thread(target=job,daemon=True).start()
    def consume(self,line):
        if self.log_file:self.log_file.write(line+'\n')
        data=telemetry(line)
        if data:
            if self.log_writer:self.log_writer.writerow([data[k] for k in HEADER]);self.csv_file.flush()
            self.status.configure(text=f"状态：{data['state']}    故障：{data['fault']}    偏差：{float(data['error_m'])*1000:.1f} mm    标记：{data['markers']}    航向估计：{float(data['yaw_rad'])*57.2958:.1f}°")
            mask=int(data['black_mask'],16)
            for i,item in enumerate(self.circles):self.canvas.itemconfigure(item,fill='#111827' if mask&(1<<i) else 'white')
            self.counts.configure(text='原始计数 FL / FR / RL / RR：'+' / '.join(data['count_'+w] for w in ['fl','fr','rl','rr']))
            return
        if line.startswith('CFG '):
            parts=line.split()
            if len(parts)==3:
                try:self.profile[parts[1]]=float(parts[2])
                except ValueError:pass
        if line=='ENDCFG':
            for item in self.tree.get_children():self.tree.delete(item)
            for key,value in self.profile.items():
                label=LABELS.get(key,key)
                self.tree.insert('',tk.END,iid=key,values=(f'{label}  [{key}]',f'{value:g}'))
            if self.pending_save:self.pending_save=False;self.save_captured()
        self.text.insert('end',line+'\n');self.text.see('end')
        if int(self.text.index('end-1c').split('.')[0])>1000:self.text.delete('1.0','300.0')
    def poll(self):
        try:
            while not self.messages.empty():
                kind,rc,text=self.messages.get_nowait();self.busy=False
                self.consume(text)
                messagebox.showinfo('编译结果','编译完成，接下来执行烧录。' if rc==0 else '编译失败，请看 reports/build.log。')
            if self.ser:
                waiting=self.ser.in_waiting
                if waiting:self.buffer.extend(self.ser.read(min(waiting,8192)))
                if len(self.buffer)>16384:self.buffer.clear();self.consume('本地接收缓冲已重置')
                for _ in range(60):
                    if b'\n' not in self.buffer:break
                    raw,_,rest=self.buffer.partition(b'\n');self.buffer=bytearray(rest)
                    self.consume(raw.rstrip(b'\r').decode('ascii',errors='replace'))
                if time.monotonic()>=self.next_send and not self.commands.empty():
                    cmd=self.commands.get_nowait();self.ser.write(cmd);self.next_send=time.monotonic()+0.10
        except (OSError,serial.SerialException) as exc:
            self.disconnect();self.consume('串口断开：'+str(exc))
        self.root.after(25,self.poll)
    def close(self):
        self.disconnect();self.root.destroy()

def self_test():
    assert telemetry('bad') is None
    example='T,100,IDLE,NONE,18,0.0000,0.0000,0.0000,0,0,0,0,0,0,0,0,0,1,2,3,4'
    assert telemetry(example)['count_rr']=='4'
    assert telemetry(example.replace(',18,',',ZZ,')) is None
    assert len({s['key'] for s in SCHEMA})==len(SCHEMA)
    root=tk.Tk();root.withdraw();p=Panel(root)
    for s in SCHEMA:p.consume('CFG '+s['key']+' 0.0')
    p.consume('CFG calibrated 0');p.consume('ENDCFG');p.consume(example);root.update()
    assert len(p.tree.get_children())==len(SCHEMA)+1
    p.close()
    (ROOT/'reports/panel_self_test.json').write_text(json.dumps({'returncode':0,'serial_opened':False}),encoding='utf8')
    print('PANEL SELF TEST PASS (no serial port opened)')
if __name__=='__main__':
    if '--self-test' in sys.argv:self_test()
    else:
        root=tk.Tk();Panel(root)
        if '--preview' in sys.argv:root.after(18000,root.destroy)
        root.mainloop()
