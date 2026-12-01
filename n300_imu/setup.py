from setuptools import setup, Extension

setup(
    name="n300_imu", version="1.0.0", packages=["n300_imu"], package_dir={"n300_imu": "."},
    data_files=[("share/ament_index/resource_index/packages", ["resource/n300_imu"]),
                ("share/n300_imu", ["package.xml"]),
                ("share/n300_imu/config", ["config/n300.yaml"]),
                ("share/n300_imu/launch", ["launch/n300.launch.py"])],
    install_requires=["setuptools", "numpy"], zip_safe=False,
    ext_modules=[Extension('n300_imu._eskf_kernel',sources=['native/eskf.cpp'],
        include_dirs=['/usr/include/eigen3'],define_macros=[('EIGEN_DONT_PARALLELIZE','1')],
        extra_compile_args=['-std=c++17','-O3'],language='c++',optional=True)],
    description="N300 Pro Python HI91 driver and independent ROS 2 publisher",
    license="Proprietary",
    entry_points={"console_scripts": ["n300_node = n300_imu.ros_node:main"]},
)
