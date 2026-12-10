"""USV Navigation / Manual-only receiver dashboard (Tkinter, no extra GUI dependencies)."""
from __future__ import annotations
import os
import queue
import tkinter as tk
from tkinter import ttk
from service import Receiver
from hardware import NEUTRAL, thrust_percent

BG = '#0b1220'
PANEL = '#152238'
PANEL2 = '#1b2c44'
BORDER = '#2a3d56'
TEXT = '#eaf1fc'
MUTED = '#aabbd3'
CYAN = '#43c9ee'
GREEN = '#36d0a0'
AMBER = '#ffbb66'
RED = '#ff707a'
FONT = 'Segoe UI'


class ThrustGauge(tk.Canvas):
    """Horizontal bipolar actuator display, zero centered, +/-100% at ends."""
    def __init__(self, parent, title, **kwargs):
        super().__init__(parent, bg=PANEL, highlightthickness=0, height=92, **kwargs)
        self.title = title
        self.percent, self.raw = 0., NEUTRAL
        self.bind('<Configure>', lambda _event: self.draw())
        self.draw()

    def set_value(self, percentage, raw):
        self.percent = float(percentage)
        self.raw = int(raw)
        self.draw()

    def draw(self):
        w = max(320, self.winfo_width())
        self.delete('all')
        self.create_text(12, 15, text=self.title, fill=TEXT, anchor='w', font=(FONT, 11, 'bold'))
        self.create_text(w-12, 15, text=f'{self.percent:+.1f}%', fill=(GREEN if self.percent > 0 else AMBER if self.percent < 0 else MUTED), anchor='e', font=(FONT, 12, 'bold'))
        x0, x1 = 30, w - 30
        mid = (x0+x1)/2
        y0, y1 = 34, 51
        self.create_rectangle(x0,y0,x1,y1,fill='#273a54',outline='')
        self.create_line(mid,y0-4,mid,y1+4,fill='#f5f8ff',width=2)
        extent = (x1-x0)/2*(min(100,max(-100,self.percent))/100)
        if extent >= 0:
            self.create_rectangle(mid,y0,mid+extent,y1,fill=GREEN,outline='')
        else:
            self.create_rectangle(mid+extent,y0,mid,y1,fill=AMBER,outline='')
        for x, caption in ((x0,'-100%'),(mid,'STOP / 0%'),(x1,'+100%')):
            self.create_text(x, 66, text=caption, fill=MUTED, anchor=('w' if x==x0 else 'e' if x==x1 else 'center'), font=(FONT, 8))
        self.create_text(w-12,83,text=f'CMD {self.raw:05d}',fill=MUTED,anchor='e',font=(FONT,8))


class Application:
    def __init__(self):
        self.root = tk.Tk()
        self.root.title('USV NAVIGATION  |  MANUAL RECEIVER')
        self.root.geometry('1080x940')
        self.root.minsize(980,900)
        self.root.configure(bg=BG)
        self.root.protocol('WM_DELETE_WINDOW', self.close)
        self.events = queue.Queue(maxsize=1000)
        self.status_values = {}
        self.toggle_vars = {}
        self.setting_flags = False
        self._make_style()
        self.build_ui()
        self.receiver = Receiver(host=os.environ.get('USV_BIND_IP', '192.168.1.1'),
                                 port=int(os.environ.get('USV_BIND_PORT', '1001')),
                                 ports={'gnss':'COM5','motor':'COM3','winch':'COM4','relay':'COM8'},
                                 log=lambda m:self.push(('log',m)),
                                 on_update=lambda kind:self.push(('update',kind)))
        self.receiver.start()
        self.refresh()
        self.root.after(100, self.update)

    def _make_style(self):
        style=ttk.Style(self.root)
        style.theme_use('clam')
        style.configure('Toggle.TCheckbutton',background=PANEL,foreground=TEXT,font=(FONT,10))
        style.map('Toggle.TCheckbutton',background=[('active',PANEL)],foreground=[('active',TEXT)])

    def label(self, parent, value, size=10, color=TEXT, bold=False, **kw):
        return tk.Label(parent,text=value,bg=kw.pop('bg',PANEL),fg=color,
                        font=(FONT,size,'bold' if bold else 'normal'),**kw)

    def card(self,parent,title,subtitle=None):
        f=tk.Frame(parent,bg=PANEL,highlightbackground=BORDER,highlightthickness=1)
        header=tk.Frame(f,bg=PANEL);header.pack(fill='x',padx=16,pady=(13,5))
        self.label(header,title,12,TEXT,True).pack(side='left')
        if subtitle: self.label(header,subtitle,9,MUTED).pack(side='right')
        return f

    def data_field(self,parent,label,id,unit='',size=12):
        f=tk.Frame(parent,bg=PANEL2,padx=10,pady=8)
        self.label(f,label.upper(),9,MUTED,bg=PANEL2).pack(anchor='w')
        txt=self.label(f,'--'+(' '+unit if unit else ''),size,TEXT,True,bg=PANEL2,anchor='w')
        txt.pack(anchor='w',pady=(2,0))
        self.status_values[id]=txt
        return f

    def build_ui(self):
        top=tk.Frame(self.root,bg=BG);top.pack(fill='x',padx=20,pady=(16,10))
        self.label(top,'USV  /  NAVIGATION',20,TEXT,True,bg=BG).pack(side='left')
        self.connection=self.label(top,'●  TCP DISCONNECTED',11,RED,True,bg=BG)
        self.connection.pack(side='right',padx=8)
        self.label(top,'MANUAL RECEIVER · COM5 GNSS',9,MUTED,bg=BG).pack(side='right',padx=16)

        upper=tk.Frame(self.root,bg=BG);upper.pack(fill='x',padx=20,pady=(0,10))
        port_card=self.card(upper,'SERIAL PORTS','확인된 장치 연결값');port_card.pack(fill='x')
        ports=tk.Frame(port_card,bg=PANEL);ports.pack(fill='x',padx=14,pady=(5,13))
        for i,(label,value) in enumerate((('GNSS','COM5 · 115200'),('THRUSTER / ESC','COM3 · 115200'),('WINCH','COM4 · 9600'),('RELAY','COM8 · 9600'))):
            c=tk.Frame(ports,bg=PANEL2,padx=12,pady=7);c.grid(row=0,column=i,sticky='ew',padx=4)
            ports.grid_columnconfigure(i,weight=1)
            self.label(c,label,9,MUTED,bg=PANEL2).pack(anchor='w')
            self.label(c,value,10,TEXT,True,bg=PANEL2).pack(anchor='w')

        main=tk.Frame(self.root,bg=BG);main.pack(fill='both',expand=True,padx=20,pady=(0,10))
        main.grid_columnconfigure(0,weight=5,uniform='columns')
        main.grid_columnconfigure(1,weight=6,uniform='columns')
        main.grid_rowconfigure(0,weight=1)
        left=tk.Frame(main,bg=BG);left.grid(row=0,column=0,sticky='nsew',padx=(0,7))
        right=tk.Frame(main,bg=BG);right.grid(row=0,column=1,sticky='nsew',padx=(7,0))

        gps=self.card(left,'GNSS / ATTITUDE','실시간 수신 상태');gps.pack(fill='x',pady=(0,12))
        fields=tk.Frame(gps,bg=PANEL);fields.pack(fill='x',padx=12,pady=(6,14))
        for i,(label,key,unit) in enumerate((('Latitude','lat','°'),('Longitude','lon','°'),('Speed','speed','kn'),('Yaw','yaw','°'),('Pitch','pitch','°'),('Roll','roll','°'))):
            self.data_field(fields,label,key,unit).grid(row=i//2,column=i%2,sticky='ew',padx=4,pady=4)
        for i in range(2):fields.grid_columnconfigure(i,weight=1)

        motor=self.card(left,'THRUSTER TELEMETRY','컨트롤러 수신값');motor.pack(fill='x',pady=(0,12))
        mfields=tk.Frame(motor,bg=PANEL);mfields.pack(fill='x',padx=12,pady=(5,14))
        for i,(label,key,unit) in enumerate((('RPM','rpm',''),('Voltage','voltage','V'),('Current','current','A'),('Motor temp','motor_temp','°C'),('Controller temp','controller_temp','°C'),('Battery current','batt',''),('Status','status',''),('AD input','ad',''))):
            self.data_field(mfields,label,key,unit,11).grid(row=i//2,column=i%2,sticky='ew',padx=4,pady=4)
        for i in range(2):mfields.grid_columnconfigure(i,weight=1)

        controls=self.card(left,'AUXILIARY CONTROL','실제 장비 명령');controls.pack(fill='x')
        cr=tk.Frame(controls,bg=PANEL);cr.pack(fill='x',padx=14,pady=(8,16))
        for i,(key,caption) in enumerate((('relay','Relay'),('esc','ESC'),('winch','Winch'))):
            var=tk.BooleanVar(value=False);self.toggle_vars[key]=var
            ttk.Checkbutton(cr,text=caption,variable=var,style='Toggle.TCheckbutton',
                            command=lambda k=key:self.local_toggle(k)).grid(row=0,column=i,sticky='w',padx=(5,18))

        thrust=self.card(right,'THRUSTER OUTPUT','명령 제한값 기준 ±100%');thrust.pack(fill='both',expand=True,pady=(0,12))
        legend=tk.Frame(thrust,bg=PANEL);legend.pack(fill='x',padx=15,pady=(1,4))
        self.label(legend,'◀ REVERSE',9,AMBER,True).pack(side='left')
        self.label(legend,'FORWARD ▶',9,GREEN,True).pack(side='right')
        self.gauges=[]
        for name in ('TH1  ·  BOW PORT / 선수 좌현','TH2  ·  STERN STBD / 선미 우현',
                     'TH3  ·  STERN PORT / 선미 좌현','TH4  ·  BOW STBD / 선수 우현'):
            gauge=ThrustGauge(thrust,name);gauge.pack(fill='both',expand=True,padx=12,pady=2)
            self.gauges.append(gauge)
        self.thrust_info=self.label(thrust,'LIMIT  2000  |  NEUTRAL  32767  |  CMD = controller code',9,MUTED)
        self.thrust_info.pack(fill='x',padx=15,pady=(4,12))

        event=self.card(right,'EVENT LOG','최근 이벤트');event.pack(fill='both',expand=True)
        self.log_widget=tk.Text(event,wrap='word',height=7,bg='#101a2c',fg=TEXT,insertbackground=TEXT,
                                relief='flat',font=('Consolas',9),state='disabled',padx=10,pady=8)
        self.log_widget.pack(fill='both',expand=True,padx=12,pady=(5,13))
        footer=tk.Frame(self.root,bg=BG);footer.pack(fill='x',padx=20,pady=(0,12))
        self.label(footer,'COMMAND DISPLAY · Positive = forward / Negative = reverse · 100% is the current received speed limit, NOT rated motor power.',9,MUTED,bg=BG).pack(side='left')

    def push(self,item):
        try:self.events.put_nowait(item)
        except queue.Full:pass

    def local_toggle(self,key):
        if self.setting_flags:return
        value=self.toggle_vars[key].get()
        func={'relay':self.receiver.set_relay,'esc':self.receiver.set_esc,'winch':self.receiver.set_winch}[key]
        if not func(value):
            self.log(f'{key.upper()} command rejected: serial port unavailable')
            self.refresh()

    def refresh(self):
        with self.receiver.lock:
            s=self.receiver.snapshot
            n,m=s.nav,s.motor
            values={'lat':f'{n.latitude:.7f}°','lon':f'{n.longitude:.7f}°',
                    'speed':f'{n.speed:.2f} kn','yaw':f'{n.yaw:.1f}°','pitch':f'{n.pitch:.1f}°','roll':f'{n.roll:.1f}°',
                    'rpm':f'{m.rpm:.1f}','voltage':f'{m.voltage:.2f} V','current':f'{m.current:.2f} A',
                    'motor_temp':f'{m.motor_temp:.1f} °C','controller_temp':f'{m.controller_temp:.1f} °C',
                    'batt':f'{m.battery_current:.2f}','status':str(m.status),'ad':str(m.ad_input)}
            connected=s.connected
            toggles={'relay':s.relay,'esc':s.esc,'winch':s.winch}
            thrust=tuple(s.thrust)
            limit=s.thrust_limit
        for key,value in values.items():self.status_values[key].config(text=value)
        self.connection.config(text='●  TCP CONNECTED' if connected else '●  TCP DISCONNECTED',
                               fg=GREEN if connected else RED)
        self.setting_flags=True
        for key,value in toggles.items():self.toggle_vars[key].set(value)
        self.setting_flags=False
        for gauge,value in zip(self.gauges,thrust):
            gauge.set_value(thrust_percent(value,limit),value)
        self.thrust_info.config(text=f'LIMIT  {limit}  |  NEUTRAL  {NEUTRAL}  |  CMD = controller code')

    def log(self,text):
        w=self.log_widget
        w.config(state='normal')
        w.insert('end',text+'\n')
        if int(w.index('end-1c').split('.')[0])>150:w.delete('1.0','31.0')
        w.see('end');w.config(state='disabled')

    def update(self):
        changed=False
        for _ in range(80):
            try:kind,data=self.events.get_nowait()
            except queue.Empty:break
            if kind=='log':self.log(data)
            if kind=='update':changed=True
        if changed:self.refresh()
        self.root.after(100,self.update)

    def close(self):
        self.receiver.close()
        self.root.destroy()

    def run(self):self.root.mainloop()


if __name__=='__main__':Application().run()
