from setuptools import find_packages, setup

package_name = "collision_detection"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    description="Air Bumper B1 baseline collision detector.",
    license="MIT",
    entry_points={
        "console_scripts": [
            "b1_detector = collision_detection.b1_detector:main",
            "c1_detector = collision_detection.c1_detector:main",
        ],
    },
)
