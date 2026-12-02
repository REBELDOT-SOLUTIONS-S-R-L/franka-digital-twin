from glob import glob

from setuptools import setup

PACKAGE = "fr3_foxglove"
setup(
    name=PACKAGE,
    version="0.1.0",
    packages=[PACKAGE],
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{PACKAGE}"]),
        (f"share/{PACKAGE}", ["package.xml"]),
        (f"share/{PACKAGE}/launch", glob("launch/*.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    description="Read-only Foxglove dashboard data for the FR3.",
    license="Apache-2.0",
    entry_points={"console_scripts": [f"fr3_viz = {PACKAGE}.fr3_viz:main"]},
)
