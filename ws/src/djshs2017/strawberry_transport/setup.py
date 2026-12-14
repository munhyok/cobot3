from glob import glob

from setuptools import find_packages, setup

package_name = "strawberry_transport"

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
    description="적재 로봇이 정해진 도로(그래프)를 따라 통로에서 교환대까지 간다.",
    license="TODO",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "transport_controller = strawberry_transport.nodes.transport_controller:main",
        ],
    },  # traffic_manager 노드는 통신 확정 뒤 추가
)
