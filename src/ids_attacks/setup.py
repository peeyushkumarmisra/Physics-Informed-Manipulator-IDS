"""
setup.py
What:  Installs ids_attacks with colcon; a library only, imported by the MitM node in
       ids_experiments.
Core:  none
Shell: setup call
"""

from setuptools import find_packages, setup

package_name = "ids_attacks"

setup(
    name=package_name,
    version="2.0.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Piyush Mishra",
    maintainer_email="im.pkm29@gmail.com",
    description="Transport-agnostic attack library for the IDS experiments.",
    license="AGPL-3.0-only",
    tests_require=["pytest"],
)
