from setuptools import find_packages, setup

package_name = "stabilization_metrics_py"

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
    maintainer="umut",
    maintainer_email="umutbugrasahin366@gmail.com",
    description=(
        "Python helper package that writes the turbulence_stabilization "
        "node's roll/translation jitter metrics to CSV."
    ),
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "stabilization_logger = stabilization_metrics_py.stabilization_logger:main",
        ],
    },
)
