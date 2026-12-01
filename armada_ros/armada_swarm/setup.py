from glob import glob

from setuptools import find_packages, setup

package_name = "armada_swarm"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Erwan",
    maintainer_email="erwan.martin666@gmail.com",
    description="Contrôle de swarm décentralisé pour ARMADA : comportements individuels",
    license="GPL-3.0-only",
    entry_points={
        "console_scripts": [
            "behavior_node = armada_swarm.behavior_node:main",
        ],
    },
)
