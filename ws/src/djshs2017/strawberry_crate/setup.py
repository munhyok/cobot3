from glob import glob

from setuptools import find_packages, setup

package_name = "strawberry_crate"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="djshs2017",
    maintainer_email="todo@example.com",
    description="상자 내부 깊이 카메라 높이맵으로 딸기 적재 구역을 고르고 적재를 확인한다.",
    license="TODO",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [],
    },
)
