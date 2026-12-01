"""Render the actual unified Qt UI and save evidence for every new pane."""
import argparse
import json
from pathlib import Path
import sys
from PyQt5 import QtCore, QtWidgets
from d457_camera.app import STYLE
from realsense_multi.app import Window


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--host", default="192.168.1.135")
    parser.add_argument("--user", default="sunrise")
    parser.add_argument("--seconds", type=float, default=30)
    parser.add_argument("--output", default="diagnostics/s600_sensors/gui")
    args = parser.parse_args()
    path = Path(args.output)
    path.mkdir(parents=True, exist_ok=True)
    app = QtWidgets.QApplication(sys.argv)
    app.setStyle("Fusion")
    app.setStyleSheet(STYLE)
    window = Window(argparse.Namespace(host=args.host,user=args.user,screenshot=None,quit_after=0))
    window.show()
    def capture():
        for index, name in ((0,"overview"),(1,"n300"),(2,"mid360"),(3,"diagnostics")):
            window.tabs.setCurrentIndex(index)
            app.processEvents()
            window.grab().save(str(path/(name+".png")))
        result = dict(n300_live=window.sensors.fresh("n300","sample"),
                      mid360_live=window.sensors.fresh("mid360","points"),
                      camera_count=len(window.panes), state=window.sensors.state,
                      camera_states={k:p.state for k,p in window.panes.items()})
        (path/"result.json").write_text(json.dumps(result,ensure_ascii=False,indent=2))
        print(json.dumps({k:v for k,v in result.items() if k not in ("state","camera_states")}))
        window.close()
    QtCore.QTimer.singleShot(int(args.seconds*1000),capture)
    return app.exec_()


if __name__ == "__main__":
    raise SystemExit(main())
