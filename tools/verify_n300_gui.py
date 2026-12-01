"""Check real connect -> stop -> reconnect and leave the verified monitor open.

Run from the repository root with python3 -m tools.verify_n300_gui.
Only the IMU's read-only acquisition is started/stopped by this smoke check.
"""

import argparse
import json
from pathlib import Path
import signal
import sys
import time

from PyQt5 import QtCore, QtGui, QtWidgets
from n300_imu.app import Window
from n300_imu.stream import DEFAULT_DEVICE, DEFAULT_BAUD


def main():
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument('--output',default=str(Path(__file__).resolve().parent.parent/'diagnostics/n300_imu/500hz'))
    output=Path(cli.parse_args().output)
    output.mkdir(parents=True,exist_ok=True)
    args=argparse.Namespace(host="192.168.1.135",user="sunrise",device=DEFAULT_DEVICE,
                            baud=DEFAULT_BAUD,local=False,connect=True,replay=None,screenshot=None)
    app=QtWidgets.QApplication(sys.argv[:1])
    font=QtGui.QFont("Noto Sans CJK SC");font.setPixelSize(13);app.setFont(font)
    window=Window(args);window.show()
    signal.signal(signal.SIGTERM,lambda *_:window.close())
    signal.signal(signal.SIGINT,lambda *_:window.close())
    phase=0; started=time.monotonic(); results={}
    def check():
        nonlocal phase,started
        try:
            age=time.monotonic()-started
            if age>25:
                raise AssertionError(f"GUI phase {phase} timeout: {window.status.text()}")
            if phase==0 and window.latest and window.latest['ready'] and window.total>=500:
                window.refresh()
                assert not window.attitude.stale
                assert window.latest['rate_hz']==500.
                assert window.latest['eskf_revision']=='1.2-gravity-constrained'
                assert len(window.latest['algorithms'])==3
                results['initial_live']=True
                window.toggle();phase=1;started=time.monotonic()
            elif phase==1 and window.worker.isFinished():
                window.refresh()
                assert window.attitude.stale
                assert not window.reset_button.isEnabled()
                assert window.connect_button.isEnabled()
                QtWidgets.QApplication.processEvents()
                window.grab().save(str(output/'disconnected_ui.png'))
                first=Path(window.record_path)
                events=[json.loads(line) for line in (first/'samples.jsonl').read_text().splitlines()]
                assert events[-1]['type']=='summary'
                results.update(disconnected_stale=True,graceful_summary=True,first_recording=str(first))
                window.toggle();phase=2;started=time.monotonic()
            elif phase==2 and window.latest and window.latest['ready'] and window.total>=8000:
                window.refresh()
                assert not window.attitude.stale
                assert window.latest['missing_samples']==0
                assert window.latest['time_resets']==0
                assert window.stats.get('crc_errors',0)==0
                QtWidgets.QApplication.processEvents()
                window.grab().save(str(output/'live_ui.png'))
                window.tabs.setCurrentIndex(1)
                QtWidgets.QApplication.processEvents()
                window.grab().save(str(output/'comparison_ui.png'))
                (output/'live_ui.json').write_text(json.dumps(window.latest,ensure_ascii=False,indent=2),encoding='utf-8')
                results.update(reconnected=True,serial_lock_released=True,second_recording=window.record_path,
                               algorithm_location=window.latest.get('algorithm_location'),
                               eskf_revision=window.latest['eskf_revision'],
                               missing_samples=window.latest['missing_samples'],crc_errors=window.stats.get('crc_errors',0),
                               live_samples=window.total,rate_hz=window.latest['rate_hz'])
                (output/'gui_validation.json').write_text(json.dumps(results,ensure_ascii=False,indent=2),encoding='utf-8')
                print(json.dumps(results,ensure_ascii=False,indent=2),flush=True)
                timer.stop()
        except Exception as exc:
            import traceback
            traceback.print_exc()
            print('GUI verification failed:',repr(exc),flush=True)
            timer.stop();window.close()
    timer=QtCore.QTimer();timer.timeout.connect(check);timer.start(100)
    sys.exit(app.exec_())


if __name__=='__main__':main()
