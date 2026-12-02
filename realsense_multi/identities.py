"""Physical camera identities confirmed by the robot owner, keyed by serial."""
MOUNTS = {
    "234222303969": {"alias": "head_d457", "display_name": "Head D457",
        "model": "RealSense D457", "location": "head", "display_order": 10},
    "143322073322": {"alias": "chest_d430", "display_name": "Chest D430",
        "model": "RealSense D430", "location": "chest", "display_order": 20},
    "235422300386": {"alias": "chassis_d457", "display_name": "Chassis D457",
        "model": "RealSense D457", "location": "chassis", "display_order": 30},
}


def named_camera(camera, sdk_model=None):
    """Keep the hardware serial and capabilities; change only its logical identity."""
    result = dict(camera)
    result["sdk_model"] = sdk_model or camera.get("sdk_model", camera["model"])
    if camera["serial"] in MOUNTS and not camera.get("mount_override"):
        result.update(MOUNTS[camera["serial"]])
    else:
        result.setdefault("display_name", camera["alias"])
    result["namespace"] = "/camera/" + result["alias"]
    return result
