"""Read a registered OAK over ROS 2 without opening the USB device."""
from realsense_multi.client import CameraClient as RosCameraClient, main as run_client
from . import CHASSIS_ALIAS


class CameraClient(RosCameraClient):
    """Read images, depth, point clouds and IMU data by OAK alias or MXID."""

    backend = "oak"


def main():
    run_client(CameraClient, default_camera=CHASSIS_ALIAS)


if __name__ == "__main__":
    main()
