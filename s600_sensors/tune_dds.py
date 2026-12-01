"""Install the bounded S600 DDS receive-buffer allowance, preserving larger limits."""
import json
from pathlib import Path
import subprocess
import tempfile
import time


def main():
    model=Path('/sys/firmware/devicetree/base/model')
    if not model.exists() or 'S600' not in model.read_text():
        raise RuntimeError('Run DDS tuning on the S600 board')
    target=Path('/etc/sysctl.d/70-s600-sensor-dds.conf')
    old=int(Path('/proc/sys/net/core/rmem_max').read_text())
    value=max(old,16777216)
    content='# S600 local camera DDS: maximum only; system default is unchanged.\nnet.core.rmem_max = '+str(value)+'\n'
    if target.exists() and target.read_text()==content and old>=16777216:
        print(json.dumps(dict(changed=False,rmem_max=old)));return
    backup=Path(__file__).resolve().parent.parent/'backups'/('dds-before-'+time.strftime('%Y%m%d_%H%M%S')+'.json')
    backup.parent.mkdir(parents=True,exist_ok=True)
    backup.write_text(json.dumps(dict(rmem_max=old,config_path=str(target),
        config_before=target.read_text() if target.exists() else None),indent=2))
    with tempfile.NamedTemporaryFile(mode='w',prefix='s600_dds_',suffix='.conf') as f:
        f.write(content);f.flush()
        subprocess.run(['sudo','-n','sysctl','-w','net.core.rmem_max='+str(value)],check=True)
        try:subprocess.run(['sudo','-n','install','-m','644',f.name,str(target)],check=True)
        except Exception:
            subprocess.run(['sudo','-n','sysctl','-w','net.core.rmem_max='+str(old)],check=True)
            raise
    print(json.dumps(dict(changed=True,rmem_max=value,backup=str(backup),config=str(target))))


if __name__=='__main__':main()
