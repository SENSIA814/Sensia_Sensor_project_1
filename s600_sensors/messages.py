"""Small cross-distro message helpers (Humble integer / Jazzy byte fields)."""


def diagnostic_level(value):
    if isinstance(value, (bytes, bytearray)):
        if len(value) != 1:
            raise ValueError("Invalid diagnostic byte")
        return value[0]
    if isinstance(value, str):
        return ord(value)
    return int(value)
