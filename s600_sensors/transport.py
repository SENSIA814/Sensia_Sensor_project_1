"""PC SSH transport, sharing the camera console's authenticated connection."""
import shlex
import subprocess
from d457_camera.transport import Transport as CameraTransport, ssh_args
from .cloud_wire import decode_cloud


class Transport(CameraTransport):
    def poll(self, timeout=.05):
        result = []
        for header, payload in super().poll(timeout):
            if payload:
                metadata = header['cloud']
                payload = decode_cloud(metadata, payload)
                metadata['wire_codec'] = metadata.get('codec', 'f32')
                metadata['codec'] = 'f32'
            result.append((header, payload))
        return result

    def connect(self):
        command = 'source "$HOME/d457_driver/d457_camera/env.sh" && exec python3 -u -m s600_sensors.bridge'
        self.process = subprocess.Popen(ssh_args(self.host, self.user)+["bash -c "+shlex.quote(command)],
            stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.PIPE, bufsize=0)
