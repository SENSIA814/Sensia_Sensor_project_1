"""Native Python/Qt monitor: raw axes, ESKF angles and gravity-free acceleration."""

import argparse
from collections import deque
import json
import math
from pathlib import Path
import queue
import signal
import sys
import threading
import time

import numpy as np
from PyQt5 import QtCore, QtGui, QtWidgets

from .eskf import rotation
from .recording import Recorder
from .stream import DEFAULT_DEVICE, DEFAULT_BAUD
from .comparison import NAMES, LABELS
from .transport import Transport

COLORS = ["#55cfed", "#ffbf69", "#be9cff"]


class Worker(QtCore.QThread):
    events = QtCore.pyqtSignal(list)
    failed = QtCore.pyqtSignal(str)
    recording = QtCore.pyqtSignal(str)

    def __init__(self, config):
        super().__init__()
        self.config = config
        self.stop_event = threading.Event()
        self.commands = queue.SimpleQueue()

    def run(self):
        transport = Transport(**self.config)
        rec = None
        try:
            transport.connect()
            if not self.config.get('separate_processing'):
                rec = Recorder(Path(__file__).resolve().parent.parent/"diagnostics/n300_imu/runs")
                self.recording.emit(str(rec.path))
            pending=[]; last=time.monotonic(); stopping=None; got_summary=False; got_error=False
            unseen=0;last_sample=None
            def flush_sample():
                nonlocal unseen
                if unseen:
                    pending.append(dict(last_sample,ui_sample_count=unseen));unseen=0
            while not transport.eof:
                if self.stop_event.is_set() and stopping is None:
                    transport.send({"op":"quit"}); stopping=time.monotonic()
                while not self.commands.empty():
                    transport.send(self.commands.get())
                for event in transport.poll(.05):
                    if rec:rec.write(event)
                    if event['type']=='recording':
                        self.recording.emit(event['path'])
                    elif event['type']=='sample' and 'ui_sample_count' in event:
                        pending.append(event)
                    elif event["type"] == "sample":
                        unseen+=1;last_sample=event
                        if unseen>=10:flush_sample()
                    elif event["type"] != "raw":
                        flush_sample();pending.append(event)
                    if event["type"] == "summary": got_summary=True
                    if event["type"] == "error": got_error=True
                if time.monotonic()-last>=.05 and (pending or unseen):
                    flush_sample()
                    self.events.emit(pending); pending=[]; last=time.monotonic()
                if stopping and time.monotonic()-stopping>4: break
            flush_sample()
            if pending: self.events.emit(pending)
            if not got_summary and not got_error and not self.stop_event.is_set():
                raise RuntimeError("SSH 采集连接中断："+transport.stderr.decode(errors="replace"))
        except Exception as exc:
            self.failed.emit(str(exc))
        finally:
            transport.close()
            if rec: rec.close()


class Plot(QtWidgets.QWidget):
    def __init__(self, title, unit, labels=("X", "Y", "Z")):
        super().__init__()
        self.title, self.unit, self.labels = title, unit, labels
        self.values = deque(maxlen=8000)
        self.setMinimumSize(330, 230)

    def append(self, t, values):
        self.values.append((t, values))
        while len(self.values)>1 and self.values[0][0]<t-16:
            self.values.popleft()

    def paintEvent(self, _):
        p = QtGui.QPainter(self); p.setRenderHint(p.Antialiasing)
        p.setPen(QtCore.Qt.NoPen); p.setBrush(QtGui.QColor("#151f2f"))
        p.drawRoundedRect(self.rect().adjusted(1,1,-1,-1),12,12)
        title_font=QtGui.QFont("Noto Sans CJK SC");title_font.setPixelSize(15);title_font.setWeight(QtGui.QFont.DemiBold)
        small_font=QtGui.QFont("Noto Sans CJK SC");small_font.setPixelSize(12)
        p.setPen(QtGui.QColor("#e5edf7")); p.setFont(title_font)
        p.drawText(18,28,self.title)
        p.setFont(small_font)
        for i,label in enumerate(self.labels):
            p.setPen(QtGui.QColor(COLORS[i])); p.drawText(18+i*82,49,label)
        p.setPen(QtGui.QColor("#92a1b7")); p.drawText(self.width()-95,28,self.unit)
        area=QtCore.QRectF(62,67,self.width()-80,self.height()-102)
        current=self.values[-1][0] if self.values else 0.
        begin=max(0.,current-15); end=max(15.,current)
        rows=[(t,v) for t,v in self.values if t>=begin and v is not None]
        a=np.array([v for _,v in rows]) if rows else np.zeros((1,3))
        low, high=float(np.nanmin(a)),float(np.nanmax(a))
        span=max(high-low,.02 if self.unit=="°/s" else .2)
        low-=span*.18; high+=span*.18
        for i in range(5):
            y=area.top()+area.height()*i/4
            p.setPen(QtGui.QColor("#263247")); p.drawLine(QtCore.QPointF(area.left(),y),QtCore.QPointF(area.right(),y))
            p.setPen(QtGui.QColor("#92a1b7")); p.drawText(QtCore.QRectF(0,y-10,55,20),QtCore.Qt.AlignRight|QtCore.Qt.AlignVCenter,f"{high-(high-low)*i/4:.2f}")
        p.drawText(QtCore.QRectF(area.left(),area.bottom()+7,area.width(),20),QtCore.Qt.AlignRight,f"{begin:.0f}–{end:.0f} s  · 最近 15 秒")
        if not rows:
            p.drawText(area,QtCore.Qt.AlignCenter,"等待有效数据")
            return
        step=max(1,len(rows)//600)
        for axis in range(3):
            path=QtGui.QPainterPath(); prev=None
            for t,v in rows[::step]:
                x=area.left()+(t-begin)/(end-begin)*area.width()
                y=area.bottom()-(v[axis]-low)/(high-low)*area.height()
                # Do not connect across angle wrapping or recording discontinuities.
                broken=prev is None or t-prev[0]>.3 or (self.unit=="deg" and abs(v[axis]-prev[1])>180)
                if broken:path.moveTo(x,y)
                else:path.lineTo(x,y)
                prev=(t,v[axis])
            p.setPen(QtGui.QPen(QtGui.QColor(COLORS[axis]),1.6)); p.drawPath(path)


class AttitudeView(QtWidgets.QWidget):
    def __init__(self):
        super().__init__(); self.q=None; self.stale=True; self.setMinimumHeight(180)

    def paintEvent(self, _):
        p=QtGui.QPainter(self);p.setRenderHint(p.Antialiasing)
        p.fillRect(self.rect(),QtGui.QColor("#151f2f"))
        p.setPen(QtGui.QColor("#e5edf7"));p.drawText(14,25,"姿态模型 · ESKF")
        if self.q is None:
            p.drawText(self.rect(),QtCore.Qt.AlignCenter,"静置初始化后显示姿态")
            return
        r=rotation(self.q)
        scale=min(self.width()/4.5,self.height()/3.6)
        camera=np.array([[.82,-.57,0],[.32,.46,-.83],[.47,.68,.55]])
        def project(v):
            v=camera@v
            return QtCore.QPointF(self.width()/2+scale*v[0],self.height()*.57+scale*v[1])
        for i in range(-2,3):
            p.setPen(QtGui.QPen(QtGui.QColor("#263247"),1))
            p.drawLine(project(np.array([i*.5,-1,-.6])),project(np.array([i*.5,1,-.6])))
            p.drawLine(project(np.array([-1,i*.5,-.6])),project(np.array([1,i*.5,-.6])))
        verts=np.array([[-.65,-.8,-.2],[.65,-.8,-.2],[.65,.8,-.2],[-.65,.8,-.2],
                        [-.65,-.8,.2],[.65,-.8,.2],[.65,.8,.2],[-.65,.8,.2]])@r.T
        faces=[(0,1,2,3),(4,5,6,7),(0,1,5,4),(1,2,6,5),(2,3,7,6),(3,0,4,7)]
        faces.sort(key=lambda f:np.mean([camera[2]@verts[i] for i in f]))
        for face in faces:
            p.setPen(QtGui.QPen(QtGui.QColor("#8de2f0" if not self.stale else "#69798f"),1.2))
            p.setBrush(QtGui.QColor("#24516b" if not self.stale else "#354357"))
            p.drawPolygon(QtGui.QPolygonF([project(verts[i]) for i in face]))
        for i,label in enumerate(("X 右","Y 前","Z 上")):
            end=project(r[:,i]*1.35)
            p.setPen(QtGui.QPen(QtGui.QColor(COLORS[i]),2))
            p.drawLine(project(np.zeros(3)),end);p.drawText(end+QtCore.QPointF(3,-3),label)
        if self.stale:
            p.setPen(QtGui.QColor("#ffbf69"));p.drawText(14,self.height()-12,"历史姿态 · 数据已过期")


class Window(QtWidgets.QMainWindow):
    def __init__(self,args):
        super().__init__(); self.args=args; self.worker=None; self.latest=None
        self.last_receive=0.;self.stats={};self.record_path="";self.failure="";self.total=0
        self.experiment_start=None;self.experiment_phase=None
        self.setWindowTitle("N300 Pro · 500 Hz / 三算法姿态对比")
        self.resize(1440,900)
        self.setStyleSheet("QMainWindow,QWidget{background:#0d1420;color:#e5edf7;font-family:'Noto Sans CJK SC';font-size:13px;} QLineEdit,QSpinBox{background:#1b283b;border:1px solid #33455c;border-radius:5px;padding:6px;} QPushButton{background:#24485c;border:1px solid #45839b;border-radius:6px;padding:9px;} QPushButton:disabled{color:#65748a;background:#1b2637;border-color:#2b394a;} QLabel{background:transparent;} QGroupBox{border:1px solid #2b394a;border-radius:8px;margin-top:10px;padding:10px;} QGroupBox::title{subcontrol-origin:margin;left:10px;}")
        root=QtWidgets.QWidget(); self.setCentralWidget(root);layout=QtWidgets.QVBoxLayout(root)
        header=QtWidgets.QHBoxLayout();title=QtWidgets.QLabel("N300 PRO  /  惯性数据与姿态")
        title.setStyleSheet("font-size:24px;font-weight:600;");header.addWidget(title);header.addStretch()
        self.live=QtWidgets.QLabel("未连接");header.addWidget(self.live);layout.addLayout(header)
        hint=QtWidgets.QLabel("S600：500 Hz 独立采集 → SSH → 本机：三算法解算 / 全速记录 / 10 Hz 绘图  |  RFU  |  Z-X-Y（312）")
        hint.setStyleSheet("color:#92a1b7;padding-bottom:10px;");layout.addWidget(hint)
        body=QtWidgets.QHBoxLayout();layout.addLayout(body,1)
        side_widget=QtWidgets.QWidget();side_widget.setFixedWidth(352);side=QtWidgets.QVBoxLayout(side_widget);side.setContentsMargins(0,0,8,0);side.setSpacing(6)
        form=QtWidgets.QFormLayout();self.host=QtWidgets.QLineEdit(args.host);self.user=QtWidgets.QLineEdit(args.user);self.device=QtWidgets.QLineEdit(args.device)
        self.device.setToolTip(args.device);form.addRow("S600",self.host);form.addRow("用户",self.user);form.addRow("串口",self.device);side.addLayout(form)
        for edit in (self.host,self.user,self.device):edit.setFixedHeight(34)
        self.device.setCursorPosition(0)
        buttons=QtWidgets.QHBoxLayout();self.connect_button=QtWidgets.QPushButton("连接并记录");self.connect_button.clicked.connect(self.toggle)
        self.reset_button=QtWidgets.QPushButton("重新静置校准");self.reset_button.setEnabled(False);self.reset_button.clicked.connect(self.recalibrate)
        self.connect_button.setFixedHeight(36);self.reset_button.setFixedHeight(36)
        buttons.addWidget(self.connect_button);buttons.addWidget(self.reset_button);side.addLayout(buttons)
        self.status=QtWidgets.QLabel(f"准备就绪 · {args.baud} / 8N1");self.status.setWordWrap(True);side.addWidget(self.status)
        self.metrics=QtWidgets.QLabel("采样率 —    CRC 错误 —");self.metrics.setWordWrap(True);side.addWidget(self.metrics)
        self.experiment_button=QtWidgets.QPushButton("开始 60 秒动作采集")
        self.experiment_button.clicked.connect(self.start_experiment);self.experiment_button.setEnabled(False)
        side.addWidget(self.experiment_button)
        self.experiment_label=QtWidgets.QLabel("动作采集：静置 → 水平平移 → 转动 → 静置")
        self.experiment_label.setWordWrap(True);self.experiment_label.setStyleSheet("color:#6ee7b7;font-size:15px;")
        side.addWidget(self.experiment_label)
        self.attitude=AttitudeView();side.addWidget(self.attitude,1)
        self.angles=QtWidgets.QLabel("Roll  —     Pitch  —     Yaw  —");self.angles.setStyleSheet("font-size:15px;color:#55cfed;");self.angles.setWordWrap(True);side.addWidget(self.angles)
        self.numbers=QtWidgets.QLabel("等待传感器数据");self.numbers.setStyleSheet("font-family:monospace;font-size:12px;color:#c0ccdc;");self.numbers.setWordWrap(True);side.addWidget(self.numbers)
        note=QtWidgets.QLabel("Yaw 为启动后的相对航向，会缓慢漂移。\n加速度原始值含重力；去重力值为估计值。\n启动 / 重新校准时静置约 2 秒。")
        note.setWordWrap(True);note.setStyleSheet("color:#ffbf69;font-size:12px;");side.addWidget(note)
        self.loglabel=QtWidgets.QLabel("连接后自动保存 CSV / JSONL / 串口原始字节");self.loglabel.setWordWrap(True);self.loglabel.setStyleSheet("color:#92a1b7;font-size:11px;");side.addWidget(self.loglabel)
        openlog=QtWidgets.QPushButton("打开数据目录");openlog.setFixedHeight(36);openlog.clicked.connect(self.open_log);side.addWidget(openlog)
        body.addWidget(side_widget)
        self.tabs=QtWidgets.QTabWidget();body.addWidget(self.tabs,1)
        raw_tab=QtWidgets.QWidget();grid=QtWidgets.QGridLayout(raw_tab);self.tabs.addTab(raw_tab,"原始数据 / ESKF")
        self.plots=[Plot("原始加速度 · 含重力","m/s²"),Plot("原始角速度","°/s"),
                    Plot("ESKF 姿态角","deg",("Roll / Y","Pitch / X","Yaw / Z")),Plot("去重力加速度 · 传感器系","m/s²")]
        for i,p in enumerate(self.plots):grid.addWidget(p,i//2,i%2)
        comparison_tab=QtWidgets.QWidget();comparison_grid=QtWidgets.QGridLayout(comparison_tab)
        self.tabs.addTab(comparison_tab,"三算法对比")
        self.comparison_plots=[Plot(f"{axis} · {about}","deg",LABELS)
                               for axis,about in (("Roll","绕 Y"),("Pitch","绕 X"),("Yaw","相对航向"))]
        self.comparison_plots.append(Plot("陀螺零偏估计 · 模长","°/s",LABELS))
        for i,p in enumerate(self.comparison_plots):comparison_grid.addWidget(p,i//2,i%2)
        self.all_plots=self.plots+self.comparison_plots
        if getattr(args,"compare",False):self.tabs.setCurrentIndex(1)
        self.timer=QtCore.QTimer(self);self.timer.timeout.connect(self.refresh);self.timer.start(100)
        if args.connect:QtCore.QTimer.singleShot(150,self.toggle)
        if args.replay:QtCore.QTimer.singleShot(150,self.load_replay)
        if args.screenshot:QtCore.QTimer.singleShot(int(args.screenshot_after*1000),self.screenshot)

    def toggle(self):
        if self.worker and self.worker.isRunning():
            self.worker.stop_event.set();self.connect_button.setEnabled(False);self.status.setText("正在结束采集并保存数据…");return
        self.failure="";self.latest=None;self.last_receive=0;self.total=0;self.stats={}
        for p in self.all_plots:p.values.clear()
        config=dict(host=self.host.text().strip(),user=self.user.text().strip(),device=self.device.text().strip(),baud=self.args.baud,local=self.args.local,separate_processing=True)
        self.worker=Worker(config);self.worker.events.connect(self.on_events);self.worker.failed.connect(self.on_failure)
        self.worker.recording.connect(self.on_recording);self.worker.finished.connect(self.on_finished)
        self.worker.start();self.connect_button.setText("断开并保存");self.status.setText("正在连接 S600…")
        for edit in (self.host,self.user,self.device):edit.setEnabled(False)

    def on_recording(self,path):
        self.record_path=path;self.loglabel.setText("正在全速记录：\n"+path);self.loglabel.setToolTip(path)

    def on_failure(self,message):
        self.failure=message;self.status.setText(message)

    def on_finished(self):
        self.connect_button.setText("连接并记录");self.connect_button.setEnabled(True);self.reset_button.setEnabled(False)
        self.experiment_button.setEnabled(False)
        if self.experiment_start is not None:
            self.experiment_start=None;self.experiment_label.setText("采集连接已结束，动作实验中断")
        for edit in (self.host,self.user,self.device):edit.setEnabled(True)
        if self.record_path:self.loglabel.setText("数据已保存：\n"+self.record_path)
        if not self.failure:self.status.setText("采集已结束，数据已保存")

    def on_events(self,events):
        for event in events:
            kind=event["type"]
            if kind=="sample":
                self.latest=event;self.last_receive=time.monotonic();self.total+=event.get('ui_sample_count',1)
                t=event["elapsed_s"]
                if self.plots[0].values and t<self.plots[0].values[-1][0]:
                    for p in self.all_plots:p.values.clear()
                for p,key in zip(self.plots,("acc_m_s2","gyro_deg_s","rpy_deg","linear_acc_body_m_s2")):
                    p.append(t,event[key])
                algorithms=event.get("algorithms",{})
                if all("rpy_deg" in algorithms.get(name,{}) for name in NAMES):
                    for axis,p in enumerate(self.comparison_plots[:3]):
                        p.append(t,[algorithms[name]["rpy_deg"][axis] for name in NAMES])
                    self.comparison_plots[3].append(t,[float(np.linalg.norm(np.degrees(algorithms[name]["bias_rad_s"]))) for name in NAMES])
                else:
                    for p in self.comparison_plots:p.append(t,None)
            elif kind=="status" or kind=="summary":self.stats=event["stats"]
            elif kind=="error":self.on_failure(event["message"])
            elif kind=="hello":self.reset_button.setEnabled(True)
            elif kind=="recalibrate":
                self.latest=None;self.attitude.q=None
                for p in self.all_plots:p.values.clear()

    def refresh(self):
        connected=bool(self.worker and self.worker.isRunning())
        age=time.monotonic()-self.last_receive
        backlog=max((self.latest.get(k,0) or 0 for k in ('receive_lag_relative_ms','pc_receive_lag_relative_ms','source_queue_lag_ms')),default=0) if self.latest else 0
        fresh=connected and age<.6 and backlog<600 and not self.failure
        self.live.setText("● 实时数据" if fresh else "● 回放 / 历史数据" if self.args.replay else "● 数据未更新")
        self.live.setStyleSheet("color:"+("#6ee7b7" if fresh else "#ffbf69")+";font-size:16px;")
        self.attitude.stale=not fresh
        d=self.latest
        if d:
            if fresh:
                self.status.setText(d["note"]+(f"  {d['calibration_progress']:.0%}" if not d["ready"] else ""))
            elif connected and not self.failure:self.status.setText("数据更新/接收积压超过 0.6 秒，显示值已过期")
            self.metrics.setText(f"{d['rate_hz']:.1f} Hz   |   {self.total:,} 帧   |   {d['temperature_c']} °C\nCRC {self.stats.get('crc_errors',0)}   缺样 {d.get('missing_samples',0)}   时间重置 {d['time_resets']}\n计算 {d.get('processing_us',0)/1000:.2f} ms   相对积压 {backlog:.1f} ms")
            self.experiment_button.setEnabled(fresh and d["ready"] and self.experiment_start is None)
            errors={name:a['error'] for name,a in d.get('algorithms',{}).items() if 'error' in a}
            if errors:self.status.setText("对比算法异常："+str(errors))
            if d["ready"]:
                self.attitude.q=d["quat_wxyz"]
                a=d["rpy_deg"];self.angles.setText(f"Roll  {a[0]:+.2f}°   Pitch  {a[1]:+.2f}°\nYaw  {a[2]:+.2f}°  （相对）")
            else:
                self.attitude.q=None;self.angles.setText("静置初始化中 · 姿态尚未有效")
            def fmt(v):return "  ".join(f"{n:+.4f}" for n in v)
            self.numbers.setText("原始加速度 [g]\n"+fmt(d["acc_g"])+"\n原始角速度 [°/s]\n"+fmt(d["gyro_deg_s"])+"\n设备内置 R / P / Y [°]（参考）\n"+fmt(d["device_rpy_deg"])+"\n重力校正："+("接受" if d["acc_update"] else "等待 / 拒绝"))
        self.attitude.update()
        for p in self.all_plots:
            if p.isVisible():p.update()
        self.update_experiment(fresh)

    def start_experiment(self):
        if not self.worker or not self.latest or not self.latest['ready']:return
        self.experiment_start=time.monotonic();self.experiment_phase=None
        self.experiment_button.setEnabled(False);self.reset_button.setEnabled(False)
        self.tabs.setCurrentIndex(1)
        self.update_experiment(True)

    def update_experiment(self,fresh):
        if self.experiment_start is None:return
        elapsed=time.monotonic()-self.experiment_start
        phases=[(10,"static_before","放稳静置，不触碰 IMU"),
                (30,"translation","尽量保持朝向，沿桌面水平往返平移、加速和减速"),
                (45,"rotation","依次缓慢绕三个轴转动，避免拉扯线缆"),
                (60,"static_after","放回开始的位置和朝向，松手静置")]
        end,phase,message=next((p for p in phases if elapsed<p[0]),(60,"complete","动作采集完成，数据已标记并保存"))
        if not fresh:end,phase,message=elapsed,"aborted","数据未更新，动作实验已中断"
        if phase!=self.experiment_phase:
            self.worker.commands.put(dict(op="marker",phase=phase,message=message))
            self.experiment_phase=phase
        self.experiment_label.setText(message+(f"\n本阶段剩余 {max(0,end-elapsed):.0f} 秒" if phase not in ("complete","aborted") else ""))
        if phase in ("complete","aborted"):
            self.experiment_start=None;self.reset_button.setEnabled(fresh)

    def recalibrate(self):
        if self.worker:self.worker.commands.put({"op":"recalibrate"})

    def open_log(self):
        if self.record_path:QtGui.QDesktopServices.openUrl(QtCore.QUrl.fromLocalFile(self.record_path))

    def load_replay(self):
        events=[]
        with Path(self.args.replay).open(encoding="utf-8") as f:
            for line in f:
                if not line.endswith("\n"):break
                event=json.loads(line)
                if event["type"]!="raw":events.append(event)
                if len(events)>=500:
                    self.on_events(events);events=[]
        if events:self.on_events(events)
        self.reset_button.setEnabled(False)
        self.record_path=str(Path(self.args.replay).resolve().parent)
        self.loglabel.setText("正在回放：\n"+self.record_path)
        self.status.setText("录制数据回放 · 非实时");self.refresh()

    def screenshot(self):
        path=Path(self.args.screenshot);path.parent.mkdir(parents=True,exist_ok=True)
        self.grab().save(str(path))
        if self.latest:path.with_suffix(".json").write_text(json.dumps(self.latest,ensure_ascii=False,indent=2),encoding="utf-8")
        if self.args.exit_after_screenshot:self.close()

    def closeEvent(self,event):
        if self.worker and self.worker.isRunning():
            self.worker.stop_event.set();event.ignore();QtCore.QTimer.singleShot(200,self.close)
        else:event.accept()


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--host",default="192.168.1.135");p.add_argument("--user",default="sunrise")
    p.add_argument("--device",default=DEFAULT_DEVICE);p.add_argument("--baud",type=int,default=DEFAULT_BAUD)
    p.add_argument("--local",action="store_true");p.add_argument("--connect",action="store_true")
    p.add_argument("--compare",action="store_true",help="Start on the three-algorithm comparison tab")
    p.add_argument("--replay");p.add_argument("--screenshot");p.add_argument("--screenshot-after",type=float,default=8)
    p.add_argument("--exit-after-screenshot",action="store_true")
    args=p.parse_args()
    app=QtWidgets.QApplication(sys.argv[:1]);font=QtGui.QFont("Noto Sans CJK SC");font.setPixelSize(13);app.setFont(font)
    window=Window(args)
    signal.signal(signal.SIGTERM,lambda *_:window.close())
    signal.signal(signal.SIGINT,lambda *_:window.close())
    window.show();sys.exit(app.exec_())


if __name__=="__main__":main()
