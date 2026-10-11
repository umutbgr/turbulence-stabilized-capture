from setuptools import find_packages, setup

package_name = "stabilizasyon_metrikleri_py"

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
        "ruzgar_stabilizasyon node'unun roll/translation jitter "
        "metriklerini CSV'ye kaydeden Python yardimci paketi."
    ),
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "stabilization_logger = stabilizasyon_metrikleri_py.stabilization_logger:main",
        ],
    },
)
