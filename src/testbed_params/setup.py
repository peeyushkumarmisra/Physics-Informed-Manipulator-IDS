"""
setup.py
What:  Installs the testbed_params Python package with colcon.
Core:  none
Shell: setup call
"""

from setuptools import find_packages, setup

PACKAGE_NAME = "testbed_params"

setup(
    name=PACKAGE_NAME,
    version="2.0.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + PACKAGE_NAME]),
        ("share/" + PACKAGE_NAME, ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Piyush Mishra",
    maintainer_email="im.pkm29@gmail.com",
    description="Loads the repository's params.yaml for Python and C++ packages.",
    license="AGPL-3.0-only",
    tests_require=["pytest"],
)
