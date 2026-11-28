from glob import glob
import os

from setuptools import find_packages, setup

package_name = "athena_sim_sensors"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (os.path.join("share", package_name, "config"), glob("config/*.yaml")),
        (os.path.join("share", package_name, "launch"), glob("launch/*.launch.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="TODO",
    maintainer_email="tommyleekaelin7@gmail.com",
    description="Emulates the VESC sensors (speed telemetry, IMU) of Athena in Isaac Sim.",
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "sensor_emulator_node = athena_sim_sensors.sensor_emulator_node:main",
        ],
    },
)
