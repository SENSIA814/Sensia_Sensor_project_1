"""Interrupt only this test's SSH preview children; never stop capture services."""
import json
from pathlib import Path
import subprocess
import shlex
import time
from PyQt5 import QtCore
from d457_camera.app import Worker as CameraWorker
from d457_camera.transport import ssh_args
from s600_sensors.panel import Worker as SensorWorker


def services():
    script = ("import subprocess; from s600_sensors.installation import capture_units; "
              "subprocess.run(['systemctl', 'show', *capture_units(), '-p', 'Id', '-p', 'MainPID', '-p', 'NRestarts'], check=True)")
    command = 'cd "$HOME/d457_driver" && python3 -c ' + shlex.quote(script)
    return subprocess.check_output(ssh_args()+[command],text=True)


def main():
    app=QtCore.QCoreApplication([])
    workers={'camera':CameraWorker(dict(host='192.168.1.135',user='sunrise',camera='head_d457',preview_fps=4,preview_mode='summary')),
             'sensors':SensorWorker('192.168.1.135','sunrise')}
    transports={key:[] for key in workers}
    for key,worker in workers.items():
        factory=worker.connection.factory
        def make(key=key,factory=factory):
            transport=factory();transports[key].append(transport);return transport
        worker.connection.factory=make
    before=services();report={};began=time.monotonic();interrupted=None
    try:
        for worker in workers.values():worker.start()
        while time.monotonic()-began<65:
            app.processEvents()
            if interrupted is None and all(w.connection.online for w in workers.values()):
                interrupted=time.monotonic()
                for key in workers:
                    owned=transports[key][-1].process
                    report[key]={'interrupted_ssh_pid':owned.pid}
                    owned.terminate()
            if interrupted is not None:
                for key,worker in workers.items():
                    if (worker.connection.reconnects and worker.connection.online and
                            worker.connection.last_packet>interrupted and 'recovered_s' not in report[key]):
                        if key=='camera' and not any(row[2]>interrupted for row in worker.take()[0].values()):continue
                        if key=='sensors':
                            packet=worker.take()
                            if not packet or packet[2]<=interrupted:continue
                        report[key]['recovered_s']=time.monotonic()-interrupted
                        report[key]['new_ssh_pid']=transports[key][-1].process.pid
                if all('recovered_s' in v for v in report.values()):break
            time.sleep(.03)
        report['service_state_unchanged']=before==services()
        report['passed']=report['service_state_unchanged'] and all('recovered_s' in report.get(k,{}) for k in workers)
    finally:
        for worker in workers.values():worker.stop_event.set()
        for worker in workers.values():
            if not worker.wait(15000):raise RuntimeError('Preview worker did not close')
    out=Path('diagnostics/s600_sensors/stress/preview_reconnect.json');out.parent.mkdir(parents=True,exist_ok=True)
    out.write_text(json.dumps(report,indent=2));print(json.dumps(report))
    if not report['passed']:raise SystemExit(1)


if __name__=='__main__':main()
