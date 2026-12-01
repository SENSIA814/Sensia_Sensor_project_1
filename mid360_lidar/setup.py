from setuptools import setup

setup(
    name="mid360_lidar", version="0.1.0", packages=["mid360_lidar"],
    package_dir={"mid360_lidar": "."},
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/mid360_lidar"]),
        ("share/mid360_lidar", ["package.xml"]),
        ("share/mid360_lidar/config", ["config/mid360.yaml", "config/mid360.rviz"]),
        ("share/mid360_lidar/launch", ["launch/mid360.launch.py"]),
    ],
    install_requires=["setuptools", "numpy"], zip_safe=False,
    description="MID-360 Python UDP driver with optional ROS 2 publishing",
    license="Proprietary",
    entry_points={"console_scripts": ["mid360_node = mid360_lidar.ros_node:main",
                                      "mid360_probe = mid360_lidar.probe:main"]},
)
