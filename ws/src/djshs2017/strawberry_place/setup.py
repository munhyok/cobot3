from glob import glob

from setuptools import find_packages, setup

package_name = "strawberry_place"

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
    description="자른 딸기를 M0609로 적재 상자의 구역까지 옮겨 내려놓는다.",
    license="TODO",
    tests_require=["pytest"],
    entry_points={"console_scripts": ["place_controller = strawberry_place.nodes.place_controller:main"]},
)
