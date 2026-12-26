from glob import glob

from setuptools import find_packages, setup

name = "bump_memory"
nodes = [
    "oracle_detector",
    "collision_memory",
    "reaction",
    "voxel_planner",
    "sim_control",
    "scenario",
    "data_logger",
]
setup(
    name=name, version="0.1.0", packages=find_packages(exclude=["test"]),
    data_files=[("share/ament_index/resource_index/packages", [f"resource/{name}"]),
                (f"share/{name}", ["package.xml"]),
                (f"share/{name}/launch", glob("launch/*.py")), (f"share/{name}/config", glob("config/*"))],
    install_requires=["setuptools"], zip_safe=True, license="GPL-3.0-only",
    entry_points={"console_scripts": [f"{n} = {name}.{n}:main" for n in nodes]},
)
