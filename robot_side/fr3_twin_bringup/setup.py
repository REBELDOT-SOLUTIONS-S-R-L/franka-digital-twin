from glob import glob

from setuptools import setup

PACKAGE = "fr3_twin_bringup"

setup(
    name=PACKAGE,
    version="0.1.0",
    packages=[],
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{PACKAGE}"]),
        (f"share/{PACKAGE}", ["package.xml", "README.md"]),
        (f"share/{PACKAGE}/config", glob("config/*.yaml")),
        (f"share/{PACKAGE}/launch", glob("launch/*.py")),
        (f"lib/{PACKAGE}", ["scripts/fr3twin"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    description="One-launch robot-side stack for the FR3 digital twin and the fr3twin starter script.",
    license="Apache-2.0",
)
