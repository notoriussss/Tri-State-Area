"""Setup configuration for the fleet_v3_core package."""

from setuptools import find_packages, setup

package_name = "fleet_v3_core"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        (
            "share/ament_index/resource_index/packages",
            ["resource/" + package_name],
        ),
        (
            "share/" + package_name,
            ["package.xml"],
        ),
    ],
    install_requires=[
        "setuptools",
    ],
    zip_safe=True,
    maintainer="Fleet Group",
    maintainer_email="fleet@example.com",
    description="Clean pure-Python core algorithms and HAL for Phineas and Ferb collector robots.",
    license="MIT",
    tests_require=[
        "pytest",
    ],
    entry_points={
        "console_scripts": [],
    },
)
