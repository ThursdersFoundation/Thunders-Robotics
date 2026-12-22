from glob import glob
import os

from setuptools import setup

package_name = "thunders_hardware"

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
    install_requires=["setuptools", "pyserial"],
    zip_safe=True,
    maintainer="Thunders Robotic Team",
    maintainer_email="team@thunders-robotic.local",
    description=(
        "Hardware bridges for the Thunders Robotic platform: serial bridge to "
        "the STM32F407 master, optional SocketCAN bridge and the supervisor."),
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "serial_bridge = thunders_hardware.serial_bridge:main",
            "can_bridge = thunders_hardware.can_bridge:main",
            "hardware_manager = thunders_hardware.hardware_manager:main",
        ],
    },
)
