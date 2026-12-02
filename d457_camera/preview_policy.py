"""ROS-independent selection of preview streams; capture settings are untouched."""
MODES = ('summary', 'images', 'cloud', 'aligned', 'imu', 'info', 'parameters', 'logs', 'all')
IMAGE_STREAMS = {'color': 'color/image_raw', 'depth': 'depth/image_rect_raw',
                 'infra1': 'infra1/image_rect_raw', 'infra2': 'infra2/image_rect_raw'}

def supports_cloud(capabilities):
    return bool(capabilities.get('depth') and capabilities.get('pointcloud', True))


def supports_aligned_depth(capabilities):
    return bool(capabilities.get('color') and capabilities.get('depth') and
                capabilities.get('aligned_depth', True))


def preview_streams(mode, capabilities, cloud_backend='board'):
    if mode not in MODES:
        raise ValueError('Unsupported preview mode: ' + str(mode))
    summary = 'color/image_raw' if capabilities.get('color') else 'depth/image_rect_raw'
    result = {summary} if capabilities.get('color') or capabilities.get('depth') else set()
    if mode in ('images', 'all'):
        result.update(topic for key, topic in IMAGE_STREAMS.items() if capabilities.get(key))
    if mode in ('cloud', 'all') and supports_cloud(capabilities):
        result.add('depth/image_rect_raw' if cloud_backend=='pc' else 'depth/color/points')
    if mode in ('aligned', 'all') and supports_aligned_depth(capabilities):
        result.add('aligned_depth_to_color/image_raw')
    if mode in ('imu', 'all'):
        if capabilities.get('gyro'): result.add('gyro/sample')
        if capabilities.get('accel'): result.add('accel/sample')
        combined=capabilities.get('combined_imu',capabilities.get('imu',True))
        if capabilities.get('gyro') and capabilities.get('accel') and combined:
            result.add('imu')
    return frozenset(result)


def wants_topic(name, kind, prefix, mode, capabilities):
    if name in ('/diagnostics', '/tf_static', '/rosout'):
        return True
    if not name.startswith(prefix):
        return False
    if mode == 'all':
        return True
    suffix = name[len(prefix):]
    if kind in ('sensor_msgs/msg/Image', 'sensor_msgs/msg/PointCloud2', 'sensor_msgs/msg/Imu',
                'sensor_msgs/msg/CompressedImage'):
        return suffix in preview_streams(mode, capabilities)
    if suffix.endswith('/metadata'):
        return mode == 'info'
    return True
