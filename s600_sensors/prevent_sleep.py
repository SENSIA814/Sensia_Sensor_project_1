"""Disable systemd sleep modes on a continuously acquiring S600, with backup."""
import json
from pathlib import Path
import subprocess
import tempfile
import time


TARGET = Path('/etc/systemd/sleep.conf.d/70-s600-sensors.conf')
CONTENT = '''# Continuous sensor acquisition requires awake USB, network and GPU devices.
[Sleep]
AllowSuspend=no
AllowHibernation=no
AllowSuspendThenHibernate=no
AllowHybridSleep=no
'''


def main():
    root = Path(__file__).resolve().parent.parent
    folder = root/'backups'
    folder.mkdir(exist_ok=True)
    record = folder/('sleep-before-'+str(time.time_ns())+'.json')
    previous = TARGET.read_text() if TARGET.exists() else None
    record.write_text(json.dumps(dict(path=str(TARGET), before=previous), indent=2))
    with tempfile.NamedTemporaryFile(mode='w', prefix='s600_sleep_') as source:
        source.write(CONTENT)
        source.flush()
        subprocess.run(['sudo', '-n', 'install', '-D', '-m', '644', source.name, str(TARGET)], check=True)
    capabilities = {}
    for method in ('CanSuspend', 'CanHibernate', 'CanHybridSleep', 'CanSuspendThenHibernate'):
        capabilities[method] = subprocess.check_output([
            'busctl', 'call', 'org.freedesktop.login1', '/org/freedesktop/login1',
            'org.freedesktop.login1.Manager', method], text=True, timeout=10).strip()
    result = dict(backup=str(record), configuration=str(TARGET), capabilities=capabilities,
                  services_restarted=False)
    print(json.dumps(result))
    if any(value != 's "no"' for value in capabilities.values()):
        raise RuntimeError('Sleep mode remains available; inspect higher-priority sleep.conf overrides')


if __name__ == '__main__':
    main()
