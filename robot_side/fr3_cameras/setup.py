from glob import glob

from setuptools import setup

PACKAGE = "fr3_cameras"
setup(
    name=PACKAGE,
    version="0.1.0",
    packages=[PACKAGE],
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{PACKAGE}"]),
        (f"share/{PACKAGE}", ["package.xml", "README.md"]),
        (f"share/{PACKAGE}/launch", glob("launch/*.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    description="Wrist webcam and RealSense D435 on ROS 2 topics, with their hand-eye calibrations as TF.",
    license="Apache-2.0",
    entry_points={"console_scripts": [
        f"webcam = {PACKAGE}.webcam:main",
        f"camera_tf = {PACKAGE}.camera_tf:main",
    ]},
)
