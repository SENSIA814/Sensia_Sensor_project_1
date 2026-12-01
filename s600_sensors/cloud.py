"""PointCloud2 decoding preserving MID360 fields, row padding and all axes."""
import numpy as np


def point_records(msg):
    types = {1: "i1", 2: "u1", 3: "i2", 4: "u2", 5: "i4", 6: "u4", 7: "f4", 8: "f8"}
    endian = ">" if msg.is_bigendian else "<"
    names, formats, offsets = [], [], []
    for field in msg.fields:
        if field.datatype not in types or field.count < 1:
            raise ValueError("Unsupported point field")
        names.append(field.name)
        base = endian + types[field.datatype]
        formats.append(base if field.count == 1 else (base, (field.count,)))
        offsets.append(field.offset)
    dtype = np.dtype(dict(names=names, formats=formats, offsets=offsets, itemsize=msg.point_step))
    if msg.row_step < msg.width * msg.point_step or len(msg.data) < msg.row_step * msg.height:
        raise ValueError("Truncated PointCloud2 or invalid row_step")
    return np.ndarray((msg.height, msg.width), dtype=dtype, buffer=msg.data,
                      strides=(msg.row_step, msg.point_step)).reshape(-1).copy()


def preview_points(msg, limit=18000):
    if limit < 1:
        raise ValueError("limit must be positive")
    data = point_records(msg)
    if not all(k in data.dtype.names for k in ("x", "y", "z", "intensity")):
        raise ValueError("MID360 cloud requires XYZ and intensity")
    data = data[::max(1, (len(data)+limit-1)//limit)]
    points = np.column_stack([data[k] for k in ("x", "y", "z", "intensity")]).astype("<f4")
    return points[np.isfinite(points).all(axis=1)]
