"""Native Qt point-cloud monitor. Acquisition runs on S600; rendering on PC."""
import argparse
from collections import deque
from datetime import datetime
import json
import math
from pathlib import Path
import signal
import sys
import threading
import time

import numpy as np
from PyQt5 import QtCore, QtGui, QtWidgets

from .points import decode_points
from .protocol import parse_data
from .transport import Transport, DEFAULT_HOST, DEFAULT_USER
from .wire import DATA


class Worker(QtCore.QThread):
    failed = QtCore.pyqtSignal(str)

    def __init__(self, config):
        super().__init__()
        self.config = config
        self.stop_event = threading.Event()
        self.lock = threading.Lock()
        self.batches = deque(maxlen=20)
        self.status = {}
        self.imu = None
        self.last_point = None
        self.display_drops = 0
        self.relative_lag = 0.
        self.bytes = 0
        self.summary = None
        self.point_rate = self.imu_rate = None

    def take(self):
        with self.lock:
            batches = list(self.batches)
            self.batches.clear()
            return batches, dict(self.status), self.imu

    def run(self):
        transport = Transport(**self.config)
        chunks = []
        last_flush = time.monotonic()
        baseline = None
        stopping = None
        rate_counts = {"point": 0, "imu": 0}
        rate_anchors = {}
        try:
            transport.connect()
            while not transport.eof:
                if self.stop_event.is_set() and stopping is None:
                    transport.stop()
                    stopping = time.monotonic()
                if stopping is not None and time.monotonic()-stopping > 7:
                    break
                for kind, raw, wall, mono in transport.poll(.03):
                    if kind == DATA:
                        packet = parse_data(raw, wall, mono,
                                            allow_zero_point_crc=self.config["allow_zero_point_crc"])
                        name = "imu" if packet.data_type == 0 else "point"
                        rate_counts[name] += packet.count
                        anchor = rate_anchors.get(name)
                        if anchor is None or packet.time_type != anchor[2] or packet.timestamp_ns < anchor[0]:
                            rate_anchors[name] = (packet.timestamp_ns, rate_counts[name], packet.time_type)
                        elif packet.timestamp_ns-anchor[0] >= 1_000_000_000:
                            rate = (rate_counts[name]-anchor[1])*1e9/(packet.timestamp_ns-anchor[0])
                            setattr(self, name+"_rate", rate)
                            rate_anchors[name] = (packet.timestamp_ns, rate_counts[name], packet.time_type)
                        now = time.monotonic()
                        difference = now-mono/1e9
                        baseline = difference if baseline is None else min(baseline, difference)
                        self.relative_lag = max(0., difference-baseline)
                        if packet.data_type == 0:
                            with self.lock:
                                self.imu = (now, next(packet.imu()))
                        else:
                            xyz, intensity, _, _ = decode_points(packet)
                            chunks.append(np.column_stack((xyz, intensity)))
                            self.last_point = now
                    else:
                        status = json.loads(raw)
                        with self.lock:
                            self.status = status
                        if status["type"] == "summary":
                            self.summary = status
                        if status["type"] == "error":
                            raise RuntimeError(status["message"])
                now = time.monotonic()
                if chunks and now-last_flush >= .05:
                    with self.lock:
                        if len(self.batches) == self.batches.maxlen:
                            self.display_drops += len(self.batches[0][1])
                        self.batches.append((now, np.concatenate(chunks)))
                    chunks.clear()
                    last_flush = now
                self.bytes = transport.byte_count
            if not self.summary and not self.stop_event.is_set():
                raise RuntimeError("SSH 数据流中断："+transport.stderr.decode(errors="replace"))
        except Exception as exc:
            self.failed.emit(str(exc))
        finally:
            transport.close()


class CloudView(QtWidgets.QWidget):
    def __init__(self):
        super().__init__()
        self.setMinimumSize(640, 480)
        self.points = np.empty((0, 4), dtype=np.float32)
        self.yaw, self.elevation, self.scale = -45., 30., 60.
        self.pan = np.zeros(2)
        self.stale = True
        self.paused = False
        self.color_mode = 0
        self.max_range = 30.
        self.mouse = None
        self.shown_points = 0

    def basis(self):
        a, e = math.radians(self.yaw), math.radians(self.elevation)
        return np.array([[-math.sin(a), math.cos(a), 0],
                         [-math.sin(e)*math.cos(a), -math.sin(e)*math.sin(a), math.cos(e)],
                         [math.cos(e)*math.cos(a), math.cos(e)*math.sin(a), math.sin(e)]])

    def reset_view(self, top=False):
        self.yaw, self.elevation = (-90., 90.) if top else (-45., 30.)
        self.scale = 60.
        self.pan[:] = 0
        self.update()

    def paintEvent(self, _):
        painter = QtGui.QPainter(self)
        painter.fillRect(self.rect(), QtGui.QColor("#0b1220"))
        width, height = self.width(), self.height()
        center = np.array([width*.5, height*.55])+self.pan
        basis = self.basis()

        def project(v):
            xy = np.asarray(v)@basis[:2].T
            return QtCore.QPointF(center[0]+xy[0]*self.scale, center[1]-xy[1]*self.scale)

        painter.setRenderHint(QtGui.QPainter.Antialiasing, False)
        extent = min(30, max(5, int(width/self.scale)))
        grid_step = max(1, int(40/self.scale))
        painter.setPen(QtGui.QPen(QtGui.QColor("#243145"), 1))
        for i in range(-extent, extent+1, grid_step):
            painter.drawLine(project([i, -extent, 0]), project([i, extent, 0]))
            painter.drawLine(project([-extent, i, 0]), project([extent, i, 0]))
        data = self.points
        if len(data):
            radius = np.linalg.norm(data[:, :3], axis=1)
            data = data[np.isfinite(data).all(axis=1) & (radius > .05) & (radius <= self.max_range)]
            if len(data) > 120000:
                data = data[::math.ceil(len(data)/120000)]
            projected = data[:, :3]@basis.T
            px = np.rint(center[0]+projected[:, 0]*self.scale).astype(int)
            py = np.rint(center[1]-projected[:, 1]*self.scale).astype(int)
            mask = (px >= 0) & (px < width-1) & (py >= 0) & (py < height-1)
            px, py, data, projected = px[mask], py[mask], data[mask], projected[mask]
            self.shown_points = len(data)
            if len(data):
                v = (data[:, 2]+1.)/3. if self.color_mode == 0 else data[:, 3]/255.
                if self.color_mode == 2:
                    v = np.linalg.norm(data[:, :3], axis=1)/self.max_range
                v = np.clip(v, 0, 1)
                anchors = np.array([[48, 92, 230], [35, 214, 219], [133, 232, 110], [255, 194, 65], [247, 90, 85]])
                colors = np.column_stack([np.interp(v, np.linspace(0, 1, 5), anchors[:, i]) for i in range(3)])
                if self.stale:
                    colors = colors*.35+45
                rgba = np.column_stack([colors, np.full(len(colors), 255)]).astype(np.uint8)
                order = np.argsort(projected[:, 2])  # nearest point wins within a pixel
                image = np.zeros((height, width, 4), dtype=np.uint8)
                x, y, rgba = px[order], py[order], rgba[order]
                image[y, x] = rgba
                image[y+1, x] = rgba
                image[y, x+1] = rgba
                qimage = QtGui.QImage(image.data, width, height, width*4, QtGui.QImage.Format_RGBA8888)
                painter.drawImage(0, 0, qimage)
        else:
            self.shown_points = 0
        painter.setRenderHint(QtGui.QPainter.Antialiasing, True)
        for vector, color, name in [([1, 0, 0], "#ff6978", "X"), ([0, 1, 0], "#82e8a6", "Y"), ([0, 0, 1], "#78aeff", "Z")]:
            painter.setPen(QtGui.QPen(QtGui.QColor(color), 2))
            end = project(vector)
            painter.drawLine(project([0, 0, 0]), end)
            painter.drawText(end+QtCore.QPointF(5, -5), name)
        painter.setPen(QtGui.QColor("#91a6be"))
        hint = (f"网格 {grid_step} m   ·   左键旋转 / 右键平移 / 滚轮缩放   ·   雷达原生坐标"
                if width >= 600 else f"网格 {grid_step} m · 拖动旋转 / 滚轮缩放")
        painter.drawText(20, height-22, hint)
        label = "历史点云 · 数据已过期" if self.stale and len(self.points) else "等待雷达数据" if not len(self.points) else "画面已暂停" if self.paused else "实时点云"
        painter.setPen(QtGui.QColor("#ffcb75" if self.stale or self.paused else "#7ce5b2"))
        painter.drawText(20, 30, label)
        painter.setPen(QtGui.QColor("#91a6be"))
        painter.drawText(20, 54, f"视野内 {self.shown_points:,} 点   |   色彩：{['高度', '反射强度', '距离'][self.color_mode]}")

    def mousePressEvent(self, event):
        self.mouse = event.pos()

    def mouseMoveEvent(self, event):
        if self.mouse is None:
            return
        delta = event.pos()-self.mouse
        self.mouse = event.pos()
        if event.buttons() & QtCore.Qt.LeftButton:
            self.yaw += delta.x()*.4
            self.elevation = max(-89., min(90., self.elevation+delta.y()*.4))
        elif event.buttons() & QtCore.Qt.RightButton:
            self.pan += [delta.x(), delta.y()]
        self.update()

    def wheelEvent(self, event):
        self.scale = max(2., min(1500., self.scale*1.15**(event.angleDelta().y()/120)))
        self.update()


class Window(QtWidgets.QMainWindow):
    def __init__(self, args):
        super().__init__()
        self.args = args
        self.worker = None
        self.history = deque()
        self.stats = {}
        self.error = ""
        self.rate_text = "点云 — 点/s   ·   IMU — Hz"
        self.setWindowTitle("MID360 · S600 雷达可视化")
        self.resize(1360, 860)
        root = QtWidgets.QWidget()
        self.setCentralWidget(root)
        outer = QtWidgets.QVBoxLayout(root)
        title = QtWidgets.QLabel("MID360  /  雷达实时观察")
        title.setStyleSheet("font-size:24px;font-weight:600;color:#edf5ff;padding:8px")
        outer.addWidget(title)
        subtitle = QtWidgets.QLabel("MID360 → S600 Python UDP 驱动 → SSH → PC 点云   |   ROS 2 接口独立运行")
        subtitle.setStyleSheet("color:#91a6be;padding:0 8px 12px")
        outer.addWidget(subtitle)
        self.live_summary = QtWidgets.QLabel("未连接 · 等待 MID360 数据")
        self.live_summary.setStyleSheet("color:#91a6be;padding:4px 8px 8px")
        outer.addWidget(self.live_summary)
        body = QtWidgets.QHBoxLayout()
        outer.addLayout(body, 1)
        panel = QtWidgets.QWidget()
        panel.setFixedWidth(292)
        side = QtWidgets.QVBoxLayout(panel)
        form = QtWidgets.QFormLayout()
        self.host, self.user = QtWidgets.QLineEdit(args.host), QtWidgets.QLineEdit(args.user)
        self.lidar_ip, self.host_ip = QtWidgets.QLineEdit(args.lidar_ip), QtWidgets.QLineEdit(args.host_ip)
        for label, field in [("S600 SSH", self.host), ("用户", self.user), ("雷达 IP", self.lidar_ip), ("雷达网口 IP", self.host_ip)]:
            form.addRow(label, field)
        side.addLayout(form)
        self.crc_compat = QtWidgets.QCheckBox("兼容点云 CRC=0 固件")
        self.crc_compat.setChecked(args.allow_zero_point_crc)
        self.crc_compat.setToolTip("本台 13.18.2.40 固件的点云 CRC 字段为零；这些点云无应用层 CRC 保证，单独计数。")
        side.addWidget(self.crc_compat)
        self.connect_button = QtWidgets.QPushButton("连接雷达")
        self.connect_button.clicked.connect(self.toggle)
        side.addWidget(self.connect_button)
        self.pause = QtWidgets.QPushButton("暂停画面")
        self.pause.setCheckable(True)
        self.pause.toggled.connect(lambda checked: self.pause.setText("恢复画面" if checked else "暂停画面"))
        side.addWidget(self.pause)
        views = QtWidgets.QHBoxLayout()
        iso, top = QtWidgets.QPushButton("三维视角"), QtWidgets.QPushButton("俯视")
        views.addWidget(iso)
        views.addWidget(top)
        side.addLayout(views)
        self.cloud = CloudView()
        iso.clicked.connect(lambda: self.cloud.reset_view())
        top.clicked.connect(lambda: self.cloud.reset_view(True))
        opts = QtWidgets.QFormLayout()
        self.integration = QtWidgets.QDoubleSpinBox()
        self.integration.setRange(.1, 2.)
        self.integration.setSingleStep(.1)
        self.integration.setValue(.5)
        self.integration.setSuffix(" s")
        opts.addRow("画面积累", self.integration)
        self.range = QtWidgets.QDoubleSpinBox()
        self.range.setRange(1, 150)
        self.range.setValue(30)
        self.range.setSuffix(" m")
        opts.addRow("显示范围", self.range)
        self.color = QtWidgets.QComboBox()
        self.color.addItems(["高度", "反射强度", "距离"])
        opts.addRow("颜色", self.color)
        side.addLayout(opts)
        self.save = QtWidgets.QPushButton("保存当前点云 PLY")
        self.save.clicked.connect(self.save_cloud)
        side.addWidget(self.save)
        self.status_label = QtWidgets.QLabel("未连接")
        self.status_label.setWordWrap(True)
        side.addWidget(self.status_label)
        self.details = QtWidgets.QLabel()
        self.details.setWordWrap(True)
        self.details.setTextInteractionFlags(QtCore.Qt.TextSelectableByMouse)
        side.addWidget(self.details)
        side.addStretch()
        note = QtWidgets.QLabel("坐标尚未标定到底盘。\n画面积累不做运动补偿。\n暂停只冻结画面，采集仍继续。")
        note.setStyleSheet("color:#91a6be")
        side.addWidget(note)
        scroll = QtWidgets.QScrollArea()
        scroll.setWidget(panel)
        scroll.setWidgetResizable(True)
        scroll.setFixedWidth(310)
        scroll.setHorizontalScrollBarPolicy(QtCore.Qt.ScrollBarAlwaysOff)
        scroll.setFrameShape(QtWidgets.QFrame.NoFrame)
        body.addWidget(scroll)
        body.addWidget(self.cloud, 1)
        self.setStyleSheet("QMainWindow,QWidget{background:#111b2b;color:#dbe9fa;font-size:13px;}"
                           "QLineEdit,QDoubleSpinBox,QComboBox{background:#1b2b40;border:1px solid #33475f;padding:6px;border-radius:5px;}"
                           "QPushButton{background:#223951;border:1px solid #3a5b79;padding:9px;border-radius:6px;}"
                           "QPushButton:hover{background:#315573;}QPushButton:disabled{color:#617084;}"
                           "QPushButton:checked{background:#855a2b;}"
                           "QScrollBar:vertical{background:#111b2b;width:8px;margin:0;}"
                           "QScrollBar::handle:vertical{background:#3a506a;min-height:30px;border-radius:4px;}"
                           "QScrollBar::add-line:vertical,QScrollBar::sub-line:vertical{height:0;}")
        self.timer = QtCore.QTimer(self)
        self.timer.timeout.connect(self.refresh)
        self.timer.start(100)
        if args.connect:
            QtCore.QTimer.singleShot(200, self.toggle)

    def toggle(self):
        if self.worker and self.worker.isRunning():
            self.worker.stop_event.set()
            self.connect_button.setEnabled(False)
            self.status_label.setText("正在停止并恢复雷达配置…")
            return
        self.history.clear()
        self.cloud.points = np.empty((0, 4), dtype=np.float32)
        self.error, self.stats = "", {}
        self.rate_text = "点云 — 点/s   ·   IMU — Hz"
        self.worker = Worker(dict(host=self.host.text().strip(), user=self.user.text().strip(),
                                  lidar_ip=self.lidar_ip.text().strip(), host_ip=self.host_ip.text().strip(),
                                  local=self.args.local, allow_zero_point_crc=self.crc_compat.isChecked()))
        self.worker.failed.connect(self.on_error)
        self.worker.finished.connect(self.stopped)
        self.worker.start()
        for field in (self.host, self.user, self.lidar_ip, self.host_ip, self.crc_compat):
            field.setEnabled(False)
        self.connect_button.setText("断开雷达")
        self.status_label.setText("正在连接 / 配置雷达…")

    def on_error(self, message):
        self.error = message
        self.status_label.setText(message)

    def stopped(self):
        self.connect_button.setText("重新连接")
        self.connect_button.setEnabled(True)
        for field in (self.host, self.user, self.lidar_ip, self.host_ip, self.crc_compat):
            field.setEnabled(True)
        self.cloud.stale = True
        self.refresh()

    def refresh(self):
        now = time.monotonic()
        w = self.worker
        if w:
            batches, stats, imu = w.take()
            self.history.extend(batches)
            # Bound memory by time AND count; a frozen UI cannot grow unbounded.
            while self.history and (self.history[0][0] < now-self.integration.value() or len(self.history) > 40):
                self.history.popleft()
            if not self.pause.isChecked() and batches:
                self.cloud.points = np.concatenate([p for _, p in self.history]) if self.history else np.empty((0, 4))
            self.stats = stats
            self.cloud.stale = (not w.isRunning() or w.last_point is None or now-w.last_point > .6 or w.relative_lag > .6)
            if not w.isRunning():
                status = "已断开 · 历史画面" if not self.error else self.error
            elif self.cloud.stale:
                status = "等待点云 / 数据过期" if not self.error else self.error
            else:
                status = "实时接收" + (" · 点云无 CRC" if stats.get("point_packets_without_crc", 0) else "")
            self.status_label.setText(status)
            n = stats.get("points", 0)
            if w.point_rate is not None and w.imu_rate is not None:
                self.rate_text = f"点云 {w.point_rate:,.0f} 点/s\nIMU {w.imu_rate:.0f} Hz"
            text = (f"{self.rate_text}\n累计点数 {n:,}\n坏包 {stats.get('invalid_packets', 0):,}"
                    f"  ·  内核丢包 {stats.get('socket_drops', 0):,}\n"
                    f"SSH 丢包 {stats.get('transport_drops_packets', 0):,}\n"
                    f"无 CRC 点云包 {stats.get('point_packets_without_crc', 0):,}\n"
                    f"相对积压 {w.relative_lag*1000:.0f} ms\n接收 {w.bytes/1e6:.1f} MB")
            if imu:
                age, (gyro, accel) = now-imu[0], imu[1]
                text += "\n\nIMU"+("（过期）" if age > .6 or not w.isRunning() else "")
                text += "\nω [rad/s]\n"+" / ".join(f"{v:.3f}" for v in gyro)
                text += "\na [m/s²]\n"+" / ".join(f"{v:.2f}" for v in accel)
            self.details.setText(text)
            self.live_summary.setText(status+"   |   "+self.rate_text.replace("\n", "   ·   ")+
                                      f"   |   坏包 {stats.get('invalid_packets', 0)} / 内核丢包 {stats.get('socket_drops', 0)} / SSH 丢包 {stats.get('transport_drops_packets', 0)}")
            self.live_summary.setStyleSheet("padding:4px 8px 8px;color:"+("#ffcb75" if self.cloud.stale else "#7ce5b2"))
        self.cloud.paused = self.pause.isChecked()
        self.cloud.color_mode = self.color.currentIndex()
        self.cloud.max_range = self.range.value()
        self.cloud.update()
        self.save.setEnabled(len(self.cloud.points) > 0)

    def save_cloud(self):
        path = Path(__file__).resolve().parent.parent/"diagnostics/mid360/snapshots"
        path.mkdir(parents=True, exist_ok=True)
        target = path/datetime.now().strftime("cloud_%Y%m%d_%H%M%S_%f.ply")
        data = self.cloud.points
        data = data[np.isfinite(data).all(axis=1) & (np.linalg.norm(data[:, :3], axis=1) > .05)]
        with target.open("w") as out:
            out.write(f"ply\nformat ascii 1.0\ncomment MID360 native frame, metres, visual snapshot\nelement vertex {len(data)}\n")
            out.write("property float x\nproperty float y\nproperty float z\nproperty uchar intensity\nend_header\n")
            np.savetxt(out, data, fmt="%.4f %.4f %.4f %d")
        self.statusBar().showMessage("已保存："+str(target), 10000)

    def closeEvent(self, event):
        if self.worker and self.worker.isRunning():
            self.worker.stop_event.set()
            self.worker.wait(10000)
            if self.worker.isRunning():
                event.ignore()
                self.status_label.setText("正在等待 SSH 采集退出…")
                return
        event.accept()


def arguments():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--host", default=DEFAULT_HOST)
    p.add_argument("--user", default=DEFAULT_USER)
    p.add_argument("--lidar-ip", default="192.168.1.132")
    p.add_argument("--host-ip", default="192.168.1.50")
    p.add_argument("--connect", action="store_true")
    p.add_argument("--local", action="store_true")
    p.add_argument("--allow-zero-point-crc", action="store_true")
    return p


def main():
    args = arguments().parse_args()
    app = QtWidgets.QApplication(sys.argv[:1])
    font = QtGui.QFont("Noto Sans CJK SC")
    font.setPixelSize(13)
    app.setFont(font)
    window = Window(args)
    window.show()
    signal.signal(signal.SIGINT, lambda *_: window.close())
    signal.signal(signal.SIGTERM, lambda *_: window.close())
    return app.exec_()


if __name__ == "__main__":
    raise SystemExit(main())
