"""Dark native multi-camera console; each detail pane owns an isolated connection."""
import argparse
import json
from pathlib import Path
import sys
import time
from PyQt5 import QtCore, QtWidgets
from d457_camera.app import STYLE, Window as CameraWindow, ImageView
from d457_camera.transport import ssh_args
from .config import binding_id, validate
from s600_sensors.panel import Monitor


class Window(QtWidgets.QMainWindow):
    def __init__(self, args):
        super().__init__()
        self.args = args
        self.panes, self.cards, self.card_labels = {}, {}, {}
        self.setWindowTitle("S600 · 传感器工作台 · 五相机 / N300 PRO / MID360")
        self.resize(1540, 1000)
        root = QtWidgets.QWidget()
        layout = QtWidgets.QVBoxLayout(root)
        layout.setContentsMargins(18, 12, 18, 12)
        self.setCentralWidget(root)
        header = QtWidgets.QHBoxLayout()
        title = QtWidgets.QLabel("S600  /  SENSOR STUDIO")
        title.setObjectName("title")
        header.addWidget(title)
        header.addStretch()
        self.state = QtWidgets.QLabel("正在读取 S600 相机清单…")
        header.addWidget(self.state)
        layout.addLayout(header)
        hint = QtWidgets.QLabel("五相机 + N300 PRO + MID360 · S600 独立采集 · Python / ROS 2 · PC 远程查看与调试")
        hint.setObjectName("muted")
        layout.addWidget(hint)
        self.tabs = QtWidgets.QTabWidget()
        layout.addWidget(self.tabs, 1)
        overview = QtWidgets.QWidget()
        self.overview = QtWidgets.QGridLayout(overview)
        self.overview.setSpacing(14)
        scroll = QtWidgets.QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setWidget(overview)
        scroll.setFrameShape(QtWidgets.QFrame.NoFrame)
        self.tabs.addTab(scroll, "全部传感器")
        self.sensors = Monitor(args.host, args.user, self)
        for sensor, page, label in (("n300", self.sensors.imu_page, "N300 PRO · IMU"),
                                    ("mid360", self.sensors.lidar_page, "MID360 · 雷达")):
            index = self.tabs.addTab(page, label)
            button = QtWidgets.QPushButton("查看数据 / 调试此设备")
            button.clicked.connect(lambda _, i=index: self.tabs.setCurrentIndex(i))
            self.sensors.cards[sensor].layout().addWidget(button)
        self.tabs.addTab(self.sensors.diagnostics_page, "IMU / 雷达诊断")
        self.tabs.currentChanged.connect(self.update_preview_selection)
        self.place_sensor_cards()
        self.error = QtWidgets.QLabel("")
        self.error.setWordWrap(True)
        layout.addWidget(self.error)
        self.load_button = QtWidgets.QPushButton("重新连接 / 读取相机清单")
        self.load_button.clicked.connect(self.load)
        layout.addWidget(self.load_button)
        self.timer = QtCore.QTimer(self)
        self.timer.timeout.connect(self.tick)
        self.timer.start(300)
        QtCore.QTimer.singleShot(100, self.load)
        if args.screenshot:
            QtCore.QTimer.singleShot(int(args.screenshot_after * 1000), self.screenshot)
        if args.quit_after:
            QtCore.QTimer.singleShot(int(args.quit_after * 1000), self.close)

    def load(self):
        if hasattr(self, "job") and self.job.state() != QtCore.QProcess.NotRunning:
            return
        self.error.setText("")
        self.load_button.setEnabled(False)
        self.job = QtCore.QProcess(self)
        self.job.finished.connect(self.loaded)
        self.job.errorOccurred.connect(lambda _: self.error.setText(self.job.errorString()))
        cmd = 'bash -c \'source "$HOME/d457_driver/d457_camera/env.sh"; python3 -m realsense_multi.catalog\''
        args = ssh_args(self.args.host, self.args.user)
        self.job.start(args[0], args[1:] + [cmd])

    def loaded(self, code, *_):
        self.load_button.setEnabled(True)
        try:
            if code:
                raise RuntimeError(bytes(self.job.readAllStandardError()).decode(errors="replace"))
            cameras = validate(json.loads(bytes(self.job.readAllStandardOutput()))["cameras"])
            if not cameras:
                raise ValueError("S600 没有已登记的相机，请运行 realsense_multi.discover")
            active_aliases = {c["alias"] for c in cameras}
            retired = {(p.camera.get("backend", "realsense"), binding_id(p.camera)): p
                       for alias, p in self.panes.items() if alias not in active_aliases}
            for slot, camera in enumerate(cameras):
                alias = camera["alias"]
                old = self.panes.get(alias)
                if old is None:
                    old = retired.get((camera.get("backend", "realsense"), binding_id(camera)))
                if old and all(old.camera.get(key) == camera.get(key) for key in
                        ("backend", "serial", "device_path", "display_name", "model", "namespace", "capabilities")):
                    if not old.worker or not old.worker.isRunning():
                        old.toggle()
                    continue
                index = self.tabs.count()
                was_selected = False
                if old:
                    if old.worker and old.worker.isRunning():
                        old.worker.stop_event.set()
                        if not old.worker.wait(8000):
                            raise RuntimeError("旧相机预览尚未退出，请稍后重新读取")
                    index = self.tabs.indexOf(old)
                    was_selected = self.tabs.currentWidget() is old
                    previous_card = self.card_labels.pop(old.alias).parentWidget()
                    del self.cards[old.alias], self.panes[old.alias]
                    self.overview.removeWidget(previous_card)
                    previous_card.deleteLater()
                    self.tabs.removeTab(index)
                    old.deleteLater()
                options = argparse.Namespace(host=self.args.host, user=self.args.user, connect=False,
                    screenshot=None, screenshot_after=20., quit_after=0., camera=camera,preview_managed=True)
                pane = CameraWindow(options)
                self.panes[alias] = pane
                self.tabs.insertTab(index, pane, camera.get("display_name", alias))
                if was_selected:
                    self.tabs.setCurrentWidget(pane)
                card = QtWidgets.QFrame()
                card.setObjectName("card")
                v = QtWidgets.QVBoxLayout(card)
                label = QtWidgets.QLabel(self.card_title(camera))
                self.card_labels[alias] = label
                label.setStyleSheet("font-size:16px;font-weight:600;padding:8px")
                v.addWidget(label)
                caps = camera["capabilities"]
                video = ImageView("RGB" if caps.get("color") else "深度 · 此模组无 RGB", not caps.get("color"))
                video.setMinimumSize(280, 180)
                v.addWidget(video, 1)
                details = QtWidgets.QLabel(camera["namespace"])
                details.setWordWrap(True)
                v.addWidget(details)
                supported = " / ".join(k.upper() for k, value in caps.items() if value)
                v.addWidget(QtWidgets.QLabel(supported))
                button = QtWidgets.QPushButton("查看此相机 / 参数调试")
                button.clicked.connect(lambda _, page=pane: self.tabs.setCurrentWidget(page))
                v.addWidget(button)
                self.overview.addWidget(card, slot // 4, slot % 4)
                self.cards[alias] = (video, details)
                pane.set_preview_active(self.tabs.currentWidget() is pane)
                pane.toggle()
            self.place_sensor_cards()
            self.update_preview_selection()
            self.sensors.start()
        except Exception as exc:
            self.error.setText("无法读取相机清单：" + str(exc))
            self.state.setText("连接失败")

    @staticmethod
    def card_title(camera):
        identity = "SN " + camera["serial"]
        if camera.get("backend") == "uvc":
            path = camera["device_path"]
            pci = path.split("pci-")[-1].split("-usb-")[0]
            port = path.split("-usb-")[-1].removesuffix("-video-index0")
            identity = "PCI " + pci + " · USB " + port
        elif camera.get("backend") == "oak":
            identity = "MXID " + camera["serial"]
        return camera.get("display_name",camera["alias"]) + "\n" + identity

    def update_preview_selection(self,*_):
        selected=self.tabs.currentWidget()
        for pane in self.panes.values():
            pane.set_preview_active(selected is pane)

    def place_sensor_cards(self):
        for i, card in enumerate(self.sensors.cards.values(), start=len(self.cards)):
            self.overview.removeWidget(card)
            self.overview.addWidget(card, i // 4, i % 4)

    def tick(self):
        live = 0
        for alias, pane in self.panes.items():
            video, details = self.cards[alias]
            suffix = "color/image_raw" if pane.camera["capabilities"].get("color") else "depth/image_rect_raw"
            frame = pane.images.get(pane.prefix + suffix)
            active = bool(frame and time.monotonic() - frame[2] < 2)
            live += int(active)
            if frame:
                video.set_frame(*frame)
            video.update()
            rates = pane.state.get("rates", {})
            fps = rates.get(pane.prefix + suffix, {}).get("hz", 0.) if active else 0.
            usb = pane.usb_speed()
            link = f"USB {usb}" if active else f"USB —（上次 {usb}）"
            details.setText(("● 实时" if active else "● 等待 / 离线") + f"   {fps:.1f} FPS   {link}\n" + pane.camera["namespace"])
            details.setStyleSheet("color:" + ("#62d9bb" if active else "#edac70"))
        if self.panes:
            extra = int(self.sensors.fresh("n300", "sample")) + int(self.sensors.fresh("mid360", "points"))
            self.state.setText(f"{live + extra} / {len(self.panes) + 2} 台实时设备  ·  {self.args.host}")

    def screenshot(self):
        path = Path(self.args.screenshot)
        path.parent.mkdir(parents=True, exist_ok=True)
        self.grab().save(str(path))
        result = {alias: {"images": list(p.images), "cloud_points": len(p.cloud[1]) if p.cloud else 0,
            "state": p.state, "hello": p.hello} for alias, p in self.panes.items()}
        result["sensors"] = self.sensors.state
        path.with_suffix(".json").write_text(json.dumps(result, ensure_ascii=False, indent=2))

    def closeEvent(self, event):
        if not self.sensors.close():
            event.ignore()
            return
        for pane in self.panes.values():
            if pane.worker:
                pane.worker.stop_event.set()
        for pane in self.panes.values():
            if pane.worker and pane.worker.isRunning():
                pane.worker.wait(8000)
            if pane.worker and pane.worker.isRunning():
                event.ignore()
                return
        if hasattr(self, "job") and self.job.state() != QtCore.QProcess.NotRunning:
            self.job.terminate()
            self.job.waitForFinished(1000)
        event.accept()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--host", default="192.168.1.135")
    parser.add_argument("--user", default="sunrise")
    parser.add_argument("--screenshot")
    parser.add_argument("--screenshot-after", type=float, default=25.)
    parser.add_argument("--quit-after", type=float, default=0.)
    args = parser.parse_args()
    app = QtWidgets.QApplication(sys.argv)
    app.setStyle("Fusion")
    app.setStyleSheet(STYLE)
    window = Window(args)
    window.show()
    sys.exit(app.exec_())


if __name__ == "__main__":
    main()
