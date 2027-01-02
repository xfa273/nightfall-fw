"""Nightfall NB01. USB pressure monitor. No writes to the serial port."""
import csv, math, statistics, sys, time
from collections import deque
from datetime import datetime
from pathlib import Path

import serial
from serial.tools import list_ports
import pyqtgraph as pg
from PySide6 import QtCore, QtWidgets as W

SCALE = 100 / 4096
HEADER = 's,Pa,gf_est,seq,ms,U1_raw,U1_degC,U2_raw,U2_degC,U2_age_ms,offset_Pa,area_cm2,machine,fan,sample,duty_pct,pwm_kHz,Irms_A,source'.split(',')

def parse(line):
    p=line.strip().split(',')
    if p[0]!='NB01':
        return
    if p[1:2]==['ERR']:
        raise ValueError('センサ異常  '+line.strip())
    if len(p)!=8:
        raise ValueError('受信データ長が不正です')
    seq,ms,a,t,b,u,age=map(int,p[1:])
    if not 260*4096<=a<=1260*4096 or (b and (not 260*4096<=b<=1260*4096 or not 0<=age<=150)):
        raise ValueError('気圧または基準値の更新時間が範囲外です')
    return seq,ms,a,t,b,u,age

def stats(rows):
    if not rows:
        return '—'
    tail=[p for s,p in rows if s>=rows[-1][0]-1.0]
    mean=statistics.mean(tail)
    peak=max(p for s,p in rows)
    # First upward 10–90 % transition, assuming the recording ends on a plateau.
    start=next((s for s,p in rows if p>=.1*mean),None)
    end=next((s for s,p in rows if p>=.9*mean),None)
    rise='—'
    if len(tail)>=20 and mean>30 and rows[0][1]<.1*mean and end and end>start:
        rise=f'{end-start:.2f} s'
    return f'末尾1秒   {mean:.1f} ± {statistics.pstdev(tail):.1f} Pa     最大   {peak:.1f} Pa     10–90%   {rise}'

def box(items):
    x=W.QComboBox()
    x.addItems(items)
    return x

def number(high,decimals=1):
    x=W.QDoubleSpinBox()
    x.setRange(0,high)
    x.setDecimals(decimals)
    x.setSpecialValueText('未設定')
    return x

def button(label,fn):
    b=W.QPushButton(label)
    b.clicked.connect(fn)
    return b

class Analyzer(W.QWidget):
    def __init__(self):
        super().__init__()
        self.setWindowTitle('Nightfall    /    NB01     •     Suction Analyzer')
        self.resize(1070,680)
        self.setStyleSheet("""
            QWidget {background:#f4f7f9; color:#153649; font-size:14px}
            QPushButton, QComboBox, QDoubleSpinBox {background:white; padding:7px;
                border:1px solid #c2d4db; border-radius:5px; min-height:23px}
            QPushButton:hover {background:#d8eeed}
            QPushButton:disabled {color:#96a9b0}
            QLabel#value {font-size:35px; font-weight:bold; color:#06746e}
            QLabel#brand {font-weight:bold; letter-spacing:2px; color:#275169}
            QPushButton#record {background:#10605d; color:white}
        """)
        layout=W.QVBoxLayout(self)
        layout.setContentsMargins(22,20,22,20)
        def row(*items):
            r=W.QHBoxLayout()
            layout.addLayout(r)
            for item in items:
                if item is None:
                    r.addStretch()
                elif isinstance(item,str):
                    r.addWidget(W.QLabel(item))
                else:
                    r.addWidget(item)
        self.dev=box([])
        self.state=W.QLabel('USB 未接続')
        brand=W.QLabel('NIGHTFALL   /   NB01')
        brand.setObjectName('brand')
        self.link=button('接続',self.connect_port)
        self.refresh=button('再検索',self.scan)
        row(brand,None,self.state,self.dev,self.refresh,self.link)
        self.machine=box(['classic r2 p2','mini r3'])
        self.fan=box(['W011','U157','U135','U141','C165','other'])
        self.fan.setEditable(True)
        self.copy=box(['1','2'])
        self.area=number(200,2)
        self.machine.currentIndexChanged.connect(lambda: self.area.setValue(0))
        self.duty=number(100)
        self.freq=number(2000,3)
        self.amps=number(10,3)
        self.fields=[self.machine,self.fan,self.copy,self.area,self.duty,self.freq,self.amps]
        row('機体',self.machine,'ファン',self.fan,'個体',self.copy,None,'有効面積 cm²',self.area)
        row('記録用メモ',None,'Duty %',self.duty,'PWM kHz',self.freq,'巻線実効 A',self.amps)
        self.value=W.QLabel('— Pa')
        self.value.setObjectName('value')
        self.force=W.QLabel('— gf')
        self.raw=W.QLabel('ファン停止中にゼロ点を取得してください')
        row(self.value,self.force,None,self.raw)
        self.chart=pg.PlotWidget(background='white')
        self.chart.setLabel('left','底面負圧',units='Pa')
        self.chart.setLabel('bottom','時間',units='s')
        self.chart.showGrid(x=True,y=True,alpha=.2)
        self.chart.setMenuEnabled(False)
        self.curve=self.chart.plot(pen=pg.mkPen('#08867c',width=2))
        layout.addWidget(self.chart,1)
        self.summary=W.QLabel('記録中はモータを手動で操作します。グラフは直近30秒です。')
        self.zero=button('ゼロ点取得  2秒',self.calibrate)
        self.rec=button('記録開始',self.record)
        self.rec.setObjectName('record')
        self.info=W.QLabel('保存先   ~/Documents/Nightfall-NB01')
        row(self.summary,None)
        row(self.zero,self.rec,button('CSV 比較',self.compare),None)
        row(self.info)
        self.port=self.file=self.overlay=None
        self.history=deque(maxlen=800)
        self.data=[]
        self.sim=False
        self.buf=b''
        self.last=None
        self.base=None
        self.z=None
        self.scan()
        self.timer=QtCore.QTimer(self)
        self.timer.timeout.connect(self.tick)
        self.timer.start(25)

    def scan(self):
        self.dev.clear()
        for p in list_ports.comports():
            if p.vid==0x2e8a and p.pid==0x000a:
                self.dev.addItem(p.device,p.device)
        self.dev.addItem('デモ（模擬値）','demo')

    def stop(self):
        if self.file:
            self.file.close()
            self.info.setText(f'保存済み   {self.file.name}')
            self.file=None
            for x in self.fields:
                x.setEnabled(True)
        self.rec.setText('記録開始')

    def reset(self,reason):
        self.stop()
        if self.port:
            self.port.close()
        self.port=None
        self.sim=False
        self.dev.setEnabled(True)
        self.refresh.setEnabled(True)
        self.link.setText('接続')
        self.last=self.base=self.z=None
        self.value.setText('— Pa')
        self.force.setText('— gf')
        self.raw.setText('再接続後にゼロ点を再取得')
        self.state.setText(reason)

    def connect_port(self):
        if self.port or self.sim:
            self.reset('切断')
            return
        name=self.dev.currentData()
        self.sim=name=='demo'
        self.start_time=self.received=time.monotonic()
        self.seq=0
        self.buf=b''
        if not self.sim:
            try:
                self.port=serial.Serial(name,115200,timeout=0)
            except serial.SerialException as e:
                self.reset(str(e))
                return
        self.link.setText('切断')
        self.state.setText('模擬値' if self.sim else 'NB01 応答待ち')
        self.dev.setEnabled(False)
        self.refresh.setEnabled(False)
        self.history.clear()
        self.curve.setData([],[])
        self.summary.setText('ファン停止中にゼロ点を取得してください')

    def calibrate(self):
        if self.last and not self.file:
            self.z=[]
            self.base=None
            self.history.clear()
            self.curve.setData([],[])
            self.value.setText('— Pa')
            self.force.setText('— gf')

    def record(self):
        if self.file:
            self.stop()
            return
        if self.base is None or self.last is None:
            self.info.setText('接続し、ゼロ点を取得してから記録してください')
            return
        path=Path.home()/'Documents/Nightfall-NB01'
        name=('DEMO_' if self.sim else '')+datetime.now().strftime('%Y%m%d_%H%M%S_%f')+'.csv'
        try:
            path.mkdir(exist_ok=True,parents=True)
            self.file=open(path/name,'x',encoding='utf-8-sig',newline='')
            self.writer=csv.writer(self.file)
            self.writer.writerow(HEADER)
        except OSError as e:
            self.stop()
            self.info.setText(str(e))
            return
        for x in self.fields:
            x.setEnabled(False)
        self.rec.setText('記録停止・保存')
        self.info.setText('記録中   '+name)
        self.data=[]
        self.history.clear()
        self.origin=self.last[1]

    def receive(self,r):
        seq,ms,a,t,b,u,age=r
        if self.last and (bool(self.last[4])!=bool(b) or ms<=self.last[1] or seq!=self.last[0]+1 or ms-self.last[1]>150):
            raise ValueError('データ欠落または基準変更')
        self.received=time.monotonic()
        self.last=r
        self.state.setText(('模擬値  ' if self.sim else 'NB01  ')+('2センサ' if b else '1センサ'))
        self.raw.setText(f'U1   {a/4096:.2f} hPa   {42.5+t/480:.1f} °C'+(f'     U2   {b/4096:.2f} hPa' if b else ''))
        d=(b-a)*SCALE
        if self.z is not None:
            self.z.append(d)
            self.summary.setText(f'ゼロ点取得中   {len(self.z)} / 50')
            if len(self.z)==50:
                self.base=statistics.mean(self.z)
                self.summary.setText(f'ゼロ点の標準偏差   {statistics.pstdev(self.z):.1f} Pa')
                self.z=None
                self.origin=ms
        if self.base is None:
            return
        dp=d-self.base
        sec=(ms-self.origin)*.001
        self.history.append((sec,dp))
        area=self.area.value()
        gf=dp*area/98.0665
        self.value.setText(f'{dp:,.1f} Pa')
        self.force.setText(f'{dp/1000:.3f} kPa   /   '+(f'約 {gf:.1f} gf' if area else '面積未設定'))
        if self.file:
            self.data.append((sec,dp))
            name=self.fan.currentText().strip()
            if name.startswith(('=','+','-','@')):
                name="'"+name
            self.writer.writerow([round(sec,3),round(dp,4),round(gf,3) if area else '',seq,ms,a,42.5+t/480,b or '',
                                  42.5+u/480 if b else '',age if b else '',self.base,area or '',
                                  self.machine.currentText(),name,self.copy.currentText(),
                                  self.duty.value() or '',self.freq.value() or '',self.amps.value() or '',
                                  'DEMO' if self.sim else 'NB01'])
            self.file.flush()
            self.summary.setText(stats(self.data))

    def tick(self):
        self.zero.setEnabled(bool(self.last) and not self.file and self.z is None)
        self.rec.setEnabled(self.base is not None)
        if not self.port and not self.sim:
            return
        try:
            if self.sim:
                while self.seq<=int((time.monotonic()-self.start_time)*25):
                    n=self.seq
                    delta=0 if not self.file else max(0,min(1,(n*40-self.origin-800)/400))*2860
                    self.receive((n,40*n,int(1013*4096-(delta+3*math.sin(n))*40.96),-8000,1013*4096,-8000,0))
                    self.seq+=1
            else:
                self.buf+=self.port.read(8192)
                if len(self.buf)>65536:
                    raise ValueError('受信形式エラー')
                while b'\n' in self.buf:
                    line,self.buf=self.buf.split(b'\n',1)
                    r=parse(line.decode('ascii',errors='ignore'))
                    if r:
                        self.receive(r)
                if time.monotonic()-self.received>2.5:
                    raise ValueError('NB01の応答なし')
            if self.history:
                x,y=zip(*self.history)
                self.curve.setData(x,y)
                self.chart.setXRange(max(0,x[-1]-30),max(4,x[-1]),padding=.01)
        except (OSError,ValueError,serial.SerialException) as e:
            self.reset(str(e))

    def compare(self):
        files,_=W.QFileDialog.getOpenFileNames(self,'測定を選択',str(Path.home()/'Documents/Nightfall-NB01'),'CSV (*.csv)')
        if not files:
            return
        self.overlay=W.QWidget()
        self.overlay.setWindowTitle('NB01    /    比較')
        self.overlay.resize(1024,640)
        layout=W.QVBoxLayout(self.overlay)
        chart=pg.PlotWidget(background='white')
        chart.setLabel('left','負圧',units='Pa')
        chart.setLabel('bottom','記録開始からの時間',units='s')
        chart.addLegend(labelTextColor='#163647')
        chart.showGrid(x=True,y=True,alpha=.2)
        layout.addWidget(chart)
        for i,name in enumerate(files):
            try:
                with open(name,encoding='utf-8-sig',newline='') as fp:
                    data=list(csv.DictReader(fp))
                q=data[0]
                rows=[(float(r['s']),float(r['Pa'])) for r in data]
                label='  '.join(q[c] for c in ['source','machine','fan','sample','duty_pct'])+'%  '+Path(name).stem[-13:-7]
                chart.plot(*zip(*rows),pen=pg.mkPen(pg.intColor(i,hues=max(5,len(files)),maxValue=165),width=2),name=label)
                layout.addWidget(W.QLabel(label+'   '+stats(rows)))
            except (OSError,ValueError,KeyError,IndexError,TypeError):
                layout.addWidget(W.QLabel('読込不可   '+Path(name).name))
        self.overlay.show()

    def closeEvent(self,event):
        self.reset('切断')
        if self.overlay:
            self.overlay.close()
        event.accept()

if __name__=='__main__':
    app=W.QApplication(sys.argv)
    panel=Analyzer()
    panel.show()
    sys.exit(app.exec())
