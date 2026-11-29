from glob import glob

from setuptools import find_packages, setup

package_name = "orion_follow"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
        ("share/" + package_name + "/launch", glob("launch/*.py")),
        ("share/" + package_name + "/urdf", glob("urdf/*.xacro")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Pranav RK",
    maintainer_email="pranavrajeshkrishnan06@gmail.com",
    description="Connects Orion (person detection and gesture recognition) to the rover driving side for the Follow! task.",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "perception_node = orion_follow.perception_node:main",
            "tracker_node = orion_follow.tracker_node:main",
            "mission_node = orion_follow.mission_node:main",
            "send_command = orion_follow.send_command:main",
        ],
    },
)
