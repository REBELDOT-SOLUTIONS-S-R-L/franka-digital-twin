import os
from glob import glob

from setuptools import setup

PACKAGE = "fr3_twin_commander"


def tree(src):
    """(install dir, files) pairs for every file below `src`, keeping the layout."""
    out = {}
    for path in glob(os.path.join(src, "**", "*"), recursive=True):
        if os.path.isfile(path):
            out.setdefault(os.path.join("share", PACKAGE, os.path.dirname(path)), []).append(path)
    return list(out.items())


setup(
    name=PACKAGE,
    version="0.1.0",
    packages=[PACKAGE],
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{PACKAGE}"]),
        (f"share/{PACKAGE}", ["package.xml", "README.md"]),
        (f"share/{PACKAGE}/config", glob("config/*.yaml")),
        (f"share/{PACKAGE}/launch", glob("launch/*.py")),
        *tree("urdf"),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    description="Checked, operator-confirmed motion of the real FR3 from the Isaac Sim digital twin.",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            f"commander = {PACKAGE}.commander:main",
            f"mock_robot = {PACKAGE}.mock_robot:main",
            f"check = {PACKAGE}.check:main",
            f"twinctl = {PACKAGE}.twinctl:main",
            f"relay = {PACKAGE}.relay:main",
        ],
    },
)
