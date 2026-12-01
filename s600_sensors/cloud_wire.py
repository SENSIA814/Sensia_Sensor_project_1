"""Lossless bounded XYZ/intensity preview compression; original ROS data is untouched."""
import zlib
from d457_camera.wire import unpack_zlib


def encode_cloud(raw):
    compressed = zlib.compress(raw, 1)
    return ('f32-zlib', compressed) if len(compressed) < len(raw) else ('f32', raw)


def decode_cloud(metadata, payload):
    count = metadata.get('count')
    if type(count) is not int or not 0 <= count <= 100000:
        raise ValueError('Invalid preview cloud count')
    expected = count * 16
    codec = metadata.get('codec', 'f32')  # Existing board versions sent raw floats.
    if codec == 'f32-zlib':
        payload = unpack_zlib(payload, expected)
    elif codec != 'f32':
        raise ValueError('Unsupported preview cloud encoding')
    if len(payload) != expected:
        raise ValueError('Invalid preview cloud length')
    return payload
