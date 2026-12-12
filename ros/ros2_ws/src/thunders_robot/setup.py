from glob import glob
import os

from setuptools import setup

package_name = "thunders_robot"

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
        "Top level orchestration for the Thunders Robotic omni-drive robot: "
        "state machine, safety gate and supervised recovery."),
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "robot_node = thunders_robot.robot_node:main",
            "robot_manager = thunders_robot.robot_manager:main",
        ],
    },
)
