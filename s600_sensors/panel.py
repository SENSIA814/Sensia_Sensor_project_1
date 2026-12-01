"""Native sensor panes embedded in the existing five-camera workbench."""
from datetime import datetime
import json
from pathlib import Path
import threading
import time
import numpy as np
from PyQt5 import QtCore, QtWidgets
from n300_imu.app import Plot, AttitudeView
from mid360_lidar.app import CloudView
from .transport import Transport


class Worker(QtCore.QThread):
    data_ready = QtCore.pyqtSignal()

    def __init__(self, host, user):
        super().__init__()
        self.host, self.user = host, user
        self.stop_event = threading.Event()
        self.lock = threading.Lock()
        self.pending = None
        self.min_offset = None
        from d457_camera.reconnect import PreviewConnection
        self.connection = PreviewConnection(lambda: Transport(self.host, self.user), self.stop_event,
                                            on_connect=self.new_connection)

    @property
    def error(self): return self.connection.error

    def new_connection(self):
        self.min_offset = None
        with self.lock:
            self.pending = None

    def take(self):
        with self.lock:
            value, self.pending = self.pending, None
            return value

    def run(self):
        self.connection.run(self.receive)

    def receive(self, header, payload):
        now = time.monotonic()
        offset = now-header['board_monotonic']
        self.min_offset = offset if self.min_offset is None else min(self.min_offset, offset)
        header['relative_backlog_s'] = max(0., offset-self.min_offset)
        with self.lock:
            notify = self.pending is None
            if not payload and self.pending and self.pending[1]:
                payload = self.pending[1]
                header['cloud'] = self.pending[0]['cloud']
            self.pending = (header, payload, now)
        if notify:
            self.data_ready.emit()


class Monitor(QtCore.QObject):
    def __init__(self, host, user, parent=None):
        super().__init__(parent)
        self.host, self.user = host, user
        self.worker = None
        self.state = {}
        self.last_receive = self.cloud_receive = 0.
        self.cloud_source_age = 0.
        self.last_stamp = None
        self.responses_seen = ""
        self.last_diagnostic_render = 0.
        self.cloud = np.empty((0, 4), dtype=np.float32)
        self.pages, self.labels, self.notes, self.cards, self.card_labels = {}, {}, {}, {}, {}
        self.imu_page = self.page("n300", "N300 PRO · 原始惯性数据 / ESKF 姿态",
            "S600 独立 500 Hz 采集 · RFU：X 右 / Y 前 / Z 上 · Yaw 是启动相对航向")
        self.attitude = AttitudeView()
        self.numbers = QtWidgets.QLabel("等待 N300 数据")
        self.numbers.setWordWrap(True)
        top = QtWidgets.QHBoxLayout()
        top.addWidget(self.attitude, 1)
        top.addWidget(self.numbers, 1)
        self.pages["n300"].addLayout(top)
        grid = QtWidgets.QGridLayout()
        self.plots = [Plot("角速度", "°/s"), Plot("加速度（含重力）", "m/s²"),
                      Plot("ESKF 姿态角", "deg", ("Roll", "Pitch", "Yaw")),
                      Plot("去重力加速度 · 传感器坐标", "m/s²")]
        for i, plot in enumerate(self.plots):
            plot.setMinimumSize(270, 180)
            grid.addWidget(plot, i//2, i%2)
        self.pages["n300"].addLayout(grid, 1)
        reset = QtWidgets.QPushButton("重新静置初始化 / 相对航向归零")
        reset.setToolTip("重置 S600 ESKF，影响该姿态话题的所有订阅者；原始采样继续")
        reset.clicked.connect(lambda: self.send(dict(op="recalibrate")))
        self.pages["n300"].addWidget(reset)
        n300_parameters = QtWidgets.QHBoxLayout()
        n300_parameters.addWidget(QtWidgets.QLabel("显示话题频率（原始采集保持 500 Hz）"))
        self.preview_hz = QtWidgets.QDoubleSpinBox()
        self.preview_hz.setRange(1., 100.)
        self.preview_hz.setValue(50.)
        self.preview_hz.setSuffix(" Hz")
        n300_parameters.addWidget(self.preview_hz)
        save_imu = QtWidgets.QPushButton("保存并重启 N300")
        save_imu.clicked.connect(lambda: self.send(dict(op="configure", sensor="n300",
            changes=dict(preview_hz=self.preview_hz.value()))))
        n300_parameters.addWidget(save_imu)
        self.pages["n300"].addLayout(n300_parameters)
        self.lidar_page = self.page("mid360", "MID360 · 三维点云 / 内置 IMU",
            "ROS 原始点云供板端调用 · PC 预览抽点 · 未进行外参融合、运动补偿或建图")
        self.cloud_view = CloudView()
        self.cloud_view.setMinimumSize(600, 350)
        self.pages["mid360"].addWidget(self.cloud_view, 1)
        bar = QtWidgets.QHBoxLayout()
        color = QtWidgets.QComboBox()
        color.addItems(["按高度着色", "按反射强度着色", "按距离着色"])
        color.currentIndexChanged.connect(lambda value: setattr(self.cloud_view, "color_mode", value))
        bar.addWidget(color)
        for title, action in (("三维视角", lambda: self.cloud_view.reset_view(False)),
                              ("俯视", lambda: self.cloud_view.reset_view(True))):
            button = QtWidgets.QPushButton(title)
            button.clicked.connect(action)
            bar.addWidget(button)
        pause = QtWidgets.QCheckBox("暂停画面")
        pause.toggled.connect(lambda value: setattr(self.cloud_view, "paused", value))
        bar.addWidget(pause)
        span = QtWidgets.QDoubleSpinBox()
        span.setRange(1., 200.)
        span.setValue(30.)
        span.setSuffix(" m 显示范围")
        span.valueChanged.connect(lambda value: setattr(self.cloud_view, "max_range", value))
        bar.addWidget(span)
        save = QtWidgets.QPushButton("保存点云 / IMU 快照")
        save.clicked.connect(self.snapshot)
        bar.addWidget(save)
        self.pages["mid360"].addLayout(bar)
        lidar_parameters = QtWidgets.QHBoxLayout()
        lidar_parameters.addWidget(QtWidgets.QLabel("点云发布频率"))
        self.publish_hz = QtWidgets.QDoubleSpinBox()
        self.publish_hz.setRange(.5, 50.)
        self.publish_hz.setValue(10.)
        self.publish_hz.setSuffix(" Hz")
        lidar_parameters.addWidget(self.publish_hz)
        self.drop_zero = QtWidgets.QCheckBox("剔除零距离点")
        self.drop_zero.setChecked(True)
        lidar_parameters.addWidget(self.drop_zero)
        save_lidar = QtWidgets.QPushButton("保存并重启 MID360")
        save_lidar.clicked.connect(lambda: self.send(dict(op="configure", sensor="mid360",
            changes=dict(publish_hz=self.publish_hz.value(), drop_zero_points=self.drop_zero.isChecked()))))
        lidar_parameters.addWidget(save_lidar)
        self.pages["mid360"].addLayout(lidar_parameters)
        self.lidar_numbers = QtWidgets.QLabel("等待雷达点云与 IMU")
        self.lidar_numbers.setWordWrap(True)
        self.pages["mid360"].addWidget(self.lidar_numbers)
        self.diagnostics_page = QtWidgets.QWidget()
        diag_layout = QtWidgets.QVBoxLayout(self.diagnostics_page)
        diag_layout.addWidget(QtWidgets.QLabel("N300 / MID360 · ROS Topic、频率、队列、校验、时间与服务日志"))
        self.diag_text = QtWidgets.QPlainTextEdit()
        self.diag_text.setReadOnly(True)
        self.diag_text.setMaximumBlockCount(2500)
        diag_layout.addWidget(self.diag_text)
        self.logs = QtWidgets.QPlainTextEdit()
        self.logs.setReadOnly(True)
        self.logs.setMaximumHeight(210)
        self.logs.setMaximumBlockCount(500)
        diag_layout.addWidget(self.logs)
        reconnect = QtWidgets.QPushButton("重新连接传感器预览")
        reconnect.clicked.connect(self.start)
        diag_layout.addWidget(reconnect)
        for sensor, name in (("n300", "N300 PRO · 独立 IMU"), ("mid360", "MID360 · 激光雷达")):
            card = QtWidgets.QFrame()
            card.setObjectName("card")
            layout = QtWidgets.QVBoxLayout(card)
            title = QtWidgets.QLabel(name)
            title.setStyleSheet("font-size:18px;font-weight:600")
            layout.addWidget(title)
            if sensor == "n300":
                self.overview_imu = AttitudeView()
                self.overview_imu.setMinimumSize(280, 180)
                layout.addWidget(self.overview_imu, 1)
            else:
                self.overview_lidar = CloudView()
                self.overview_lidar.setMinimumSize(280, 180)
                self.overview_lidar.scale = 25.
                layout.addWidget(self.overview_lidar, 1)
            label = QtWidgets.QLabel("等待传感器数据")
            label.setWordWrap(True)
            layout.addWidget(label)
            layout.addWidget(QtWidgets.QLabel("/"+sensor+"/* · S600 常驻服务"))
            self.cards[sensor], self.card_labels[sensor] = card, label
        self.timer = QtCore.QTimer(self)
        self.timer.timeout.connect(self.tick)
        self.timer.start(100)
        QtCore.QTimer.singleShot(200, self.start)

    def page(self, sensor, title, hint):
        page = QtWidgets.QWidget()
        layout = QtWidgets.QVBoxLayout(page)
        heading = QtWidgets.QLabel(title)
        heading.setStyleSheet("font-size:22px;font-weight:600")
        layout.addWidget(heading)
        label = QtWidgets.QLabel("正在连接 S600…")
        label.setWordWrap(True)
        self.labels[sensor] = label
        layout.addWidget(label)
        note = QtWidgets.QLabel(hint)
        note.setWordWrap(True)
        layout.addWidget(note)
        controls = QtWidgets.QHBoxLayout()
        for action, text in (("start", "启动此设备"), ("stop", "停止此设备"),
                             ("restart", "重启此设备"), ("status", "查看服务"), ("logs", "读取日志")):
            button = QtWidgets.QPushButton(text)
            button.setToolTip("仅操作此传感器的 S600 服务；停止会影响所有订阅者")
            button.clicked.connect(lambda _, s=sensor, a=action: self.send(dict(op="service", sensor=s, action=a)))
            controls.addWidget(button)
        layout.addLayout(controls)
        reply = QtWidgets.QLabel("")
        reply.setWordWrap(True)
        self.notes[sensor] = reply
        layout.addWidget(reply)
        self.pages[sensor] = layout
        return page

    def start(self):
        if self.worker and self.worker.isRunning():
            return
        self.state = {}
        self.last_receive = self.cloud_receive = 0.
        self.last_stamp = None
        self.synced_parameters = set()
        self.worker = Worker(self.host, self.user)
        self.worker.data_ready.connect(self.receive_data, QtCore.Qt.QueuedConnection)
        self.worker.start()

    def send(self, cmd):
        cmd = dict(cmd, id=time.monotonic_ns())
        if not self.worker or not self.worker.isRunning() or not self.worker.connection.submit(cmd):
            self.logs.appendPlainText('连接未就绪或命令队列已满；此命令未发送，请恢复连接后重试')

    def fresh(self, sensor, key):
        now = time.monotonic()
        rate = self.state.get(sensor+"_rates", {}).get(key, {})
        return (bool(rate) and now-self.last_receive < .6 and
                rate.get("age", 99)+now-self.last_receive < .6 and
                self.state.get("relative_backlog_s", 99) < .6 and
                bool(self.worker and self.worker.isRunning() and self.worker.connection.online))

    def receive_data(self):
        """Consume the newest packet promptly, independently of the paint timer."""
        incoming = self.worker.take() if self.worker else None
        if incoming:
            self.state, payload, self.last_receive = incoming
            data = self.state.get("n300")
            if data and data.get("stamp_ns") != self.last_stamp:
                if self.last_stamp is not None and data.get("elapsed_s", 0) < getattr(self, "last_elapsed", 0):
                    for plot in self.plots:
                        plot.values.clear()
                self.last_stamp = data["stamp_ns"]
                t = data["elapsed_s"]
                self.last_elapsed = t
                for plot, key in zip(self.plots, ("gyro_deg_s", "acc_m_s2", "rpy_deg", "linear_acc_body_m_s2")):
                    if data.get(key) is not None:
                        plot.append(t, data[key])
                self.attitude.q = data.get("quat_wxyz")
            if payload:
                count = self.state["cloud"]["count"]
                if len(payload) == count*16:
                    self.cloud = np.frombuffer(payload, dtype="<f4").reshape(-1, 4).copy()
                    self.cloud_receive = self.last_receive
                    self.cloud_source_age = self.state["cloud"].get("age", 0)
            responses = json.dumps(self.state.get("responses", []), ensure_ascii=False)
            if responses != self.responses_seen:
                self.responses_seen = responses
                if responses != "[]":
                    self.logs.setPlainText(responses)
                    for response in self.state["responses"]:
                        target = response.get("sensor", "n300")
                        if target in self.notes:
                            message = response.get("message", "")
                            self.notes[target].setText(("✓ " if response.get("ok") else "✗ ")+message[:260])
            for sensor in ("n300", "mid360"):
                rows = self.state.get(sensor+"_diagnostics", [])
                if sensor not in self.synced_parameters and rows:
                    options = rows[0]["values"].get("options", {})
                    if options:
                        if sensor == "n300":
                            self.preview_hz.setValue(options["preview_hz"])
                        else:
                            self.publish_hz.setValue(options["publish_hz"])
                            self.drop_zero.setChecked(options["drop_zero_points"])
                        self.synced_parameters.add(sensor)

    def tick(self):
        self.receive_data()
        if self.diag_text.isVisible() and time.monotonic()-self.last_diagnostic_render > 1:
            scroll = self.diag_text.verticalScrollBar().value()
            self.diag_text.setPlainText(json.dumps(self.state, ensure_ascii=False, indent=2))
            self.diag_text.verticalScrollBar().setValue(scroll)
            self.last_diagnostic_render = time.monotonic()
        n300_fresh = self.fresh("n300", "sample")
        lidar_fresh = self.fresh("mid360", "points")
        data = self.state.get("n300", {})
        n300_label = ("● 实时" if n300_fresh else "● 等待 / 数据已过期")
        n300_label += f"   {data.get('rate_hz', 0) if n300_fresh else 0:.1f} Hz · {data.get('note', '等待 N300 服务')}"
        mid_rate = self.state.get("mid360_rates", {}).get("points", {})
        lidar_label = ("● 实时" if lidar_fresh else "● 等待 / 数据已过期")
        lidar_label += f"   {mid_rate.get('hz', 0) if lidar_fresh else 0:.1f} Hz · 预览 {len(self.cloud):,} 点"
        diag = self.state.get("mid360_diagnostics", [])
        if diag:
            lidar_label += "\n"+diag[0]["message"]
        if self.worker and self.worker.error:
            n300_label += "\n"+self.worker.error
            lidar_label += "\n"+self.worker.error
        for sensor, label, live in (("n300", n300_label, n300_fresh), ("mid360", lidar_label, lidar_fresh)):
            self.labels[sensor].setText(label)
            card_label = label
            if sensor == "n300" and live:
                card_label = f"● 实时 {data.get('rate_hz',0):.1f} Hz\n"+("ESKF 已初始化 · 相对航向" if data.get("ready") else "静置初始化中")
            if sensor == "mid360" and live:
                card_label = f"● 实时 {mid_rate.get('hz',0):.1f} Hz · {len(self.cloud):,} 点"
                if diag and diag[0]["values"].get("point_packets_without_crc"):
                    card_label += "\n固件点云无 CRC · 兼容接收"
            self.card_labels[sensor].setText(card_label)
            for widget in (self.labels[sensor], self.card_labels[sensor]):
                widget.setStyleSheet("color:"+("#62d9bb" if live else "#edac70"))
        self.attitude.stale = not n300_fresh
        self.attitude.update()
        self.overview_imu.q = self.attitude.q
        self.overview_imu.stale = not n300_fresh
        self.overview_imu.update()
        if data:
            def fmt(key, digits=3):
                value = data.get(key)
                return "等待初始化" if value is None else "  /  ".join(f"{v:.{digits}f}" for v in value)
            self.numbers.setText("ESKF 四元数 wxyz："+fmt("quat_wxyz", 6)+"\nR / P / Y [°]："+
                fmt("rpy_deg")+f"\n温度 {data.get('temperature_c')} °C · 气压 {data.get('pressure_pa', 0):.1f} Pa"+
                "\n磁场 [µT]："+fmt("mag_ut")+"\n厂内姿态参考 [°]："+fmt("device_rpy_deg"))
        for plot in self.plots:
            plot.update()
        if not self.cloud_view.paused:
            self.cloud_view.points = self.cloud
        self.cloud_view.stale = (not lidar_fresh or
            time.monotonic()-self.cloud_receive+self.cloud_source_age > .6)
        self.cloud_view.update()
        self.overview_lidar.points = self.cloud
        self.overview_lidar.stale = self.cloud_view.stale
        self.overview_lidar.update()
        mid_imu = self.state.get("mid360_imu", {})
        text = "  ·  ".join(label+"："+" / ".join(f"{v:.3f}" for v in mid_imu.get(key, []))
                           for label,key in (("角速度 [rad/s]","gyro"),("加速度 [m/s²]","accel")))
        self.lidar_numbers.setText(text+
            f"\n预览队列丢弃 {self.state.get('preview_drops', 0)} 次 · 相对传输积压 {self.state.get('relative_backlog_s', 0)*1000:.1f} ms")

    def snapshot(self):
        root = Path(__file__).resolve().parent.parent / "diagnostics/s600_sensors/snapshots" / datetime.now().strftime("%Y%m%d_%H%M%S_%f")
        root.mkdir(parents=True)
        state = dict(self.state, snapshot_n300_fresh=self.fresh("n300", "sample"),
                     snapshot_mid360_fresh=self.fresh("mid360", "points"),
                     snapshot_cloud_age_s=time.monotonic()-self.cloud_receive+self.cloud_source_age,
                     note="Preview snapshot; not lossless recording or synchronized sensor capture")
        (root/"state.json").write_text(json.dumps(state, ensure_ascii=False, indent=2))
        np.save(root/"mid360_xyzi.npy", self.cloud)
        with (root/"mid360_preview.ply").open("w") as stream:
            stream.write("ply\nformat ascii 1.0\nelement vertex "+str(len(self.cloud))+"\nproperty float x\nproperty float y\nproperty float z\nproperty float intensity\nend_header\n")
            np.savetxt(stream, self.cloud, fmt="%.5f %.5f %.5f %.1f")
        self.logs.appendPlainText("已保存："+str(root))
        self.notes["mid360"].setText("已保存："+str(root))

    def close(self):
        self.timer.stop()
        if self.worker:
            self.worker.stop_event.set()
            return self.worker.wait(8000)
        return True
