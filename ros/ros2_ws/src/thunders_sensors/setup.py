from glob import glob
import os

from setuptools import setup

package_name = "thunders_sensors"

setup(
    name=package_name,
    version="1.0.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", [
            os.path.join("resource", package_name)]),
        (os.path.join("share", package_name), ["package.xml"]),
        (os.path.join("share", package_name, "launch"), glob("launch/*.launch.py")),
        (os.path.join("share", package_name, "config"), glob("config/*.yaml")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Thunders Robotic Team",
    maintainer_email="team@thunders-robotic.local",
    description=(
        "Sensor nodes for the Thunders Robotic platform: IMU refinement, "
        "lidar scan assembly, USB camera, NMEA GPS and fusion."),
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "imu_node = thunders_sensors.imu_node:main",
            "lidar_node = thunders_sensors.lidar_node:main",
            "camera_node = thunders_sensors.camera_node:main",
            "gps_node = thunders_sensors.gps_node:main",
            "sensor_fusion_node = thunders_sensors.sensor_fusion_node:main",
        ],
    },
)
