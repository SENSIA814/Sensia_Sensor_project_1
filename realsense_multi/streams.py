"""Public camera stream names and the active acquisition rates used in diagnostics."""
import json

from .config import camera_paths

STREAM_TOPICS = {
    'color': 'color/image_raw',
    'depth': 'depth/image_rect_raw',
    'infra1': 'infra1/image_rect_raw',
    'infra2': 'infra2/image_rect_raw',
    'aligned_depth': 'aligned_depth_to_color/image_raw',
    'pointcloud': 'depth/color/points',
    'gyro': 'gyro/sample',
    'accel': 'accel/sample',
    'imu': 'imu',
}


def supports(camera, stream):
    caps = camera['capabilities']
    if stream in caps:
        return bool(caps[stream])
    if stream == 'imu' and 'combined_imu' in caps:
        return bool(caps['combined_imu'])
    if camera.get('backend', 'realsense') == 'realsense':
        # Older RealSense registries only described the physical streams.
        if stream == 'aligned_depth':
            return bool(caps.get('color') and caps.get('depth'))
        if stream == 'pointcloud':
            return bool(caps.get('depth'))
        if stream == 'imu':
            return bool(caps.get('gyro') and caps.get('accel'))
    return False


def active_config(camera):
    path = camera_paths(camera)['status']
    return json.loads(path.read_text()).get('active_config', {}) if path.exists() else {}


def acquisition_rates(camera, config):
    """Return expected rates only for configured streams the camera provides."""
    if not config:
        raise ValueError('Missing active acquisition profile for ' + camera['alias'])
    backend = camera.get('backend', 'realsense')
    if backend == 'oak':
        depth = infrared = float(config['fps'])
        color = float(config.get('rgb_fps', depth))
        gyro = accel = float(config.get('imu_hz', 100))
    else:
        def profile_rate(key, default):
            return float(str(config.get(key, default)).split(',')[-1])
        color = profile_rate('color_profile' if backend == 'uvc' else 'rgb_camera.color_profile', 60)
        depth = profile_rate('depth_module.depth_profile', 30)
        infrared = profile_rate('depth_module.infra_profile', 30)
        gyro = float(config.get('gyro_fps', 200))
        accel = float(config.get('accel_fps', 100))

    rates = dict(color=color, depth=depth, infra1=infrared, infra2=infrared, gyro=gyro, accel=accel,
                 aligned_depth=depth, pointcloud=depth, imu=min(gyro, accel) if backend == 'oak' else gyro)
    enabled = {stream: supports(camera, stream) and config.get('enable_' + stream, True)
               for stream in STREAM_TOPICS}
    enabled['aligned_depth'] &= bool(enabled['depth'] and enabled['color'] and config.get('align_depth.enable', True))
    enabled['pointcloud'] &= bool(enabled['depth'] and config.get('pointcloud__neon_.enable', True))
    enabled['imu'] &= bool(enabled['gyro'] and enabled['accel'] and config.get('unite_imu_method', True))
    result = {topic: rates[stream] for stream, topic in STREAM_TOPICS.items() if enabled[stream]}
    if not result or any(not 0 < rate < float('inf') for rate in result.values()):
        raise ValueError('No valid acquisition rates for camera ' + camera['alias'])
    return result
