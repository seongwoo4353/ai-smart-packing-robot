from glob import glob

from setuptools import find_packages, setup

package_name = "cobot2_bringup"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="cobot2 team",
    maintainer_email="todo@todo.todo",
    description="통합 launch: 가짜 · 실제 노드 + 시스템 점검 + 조작 명령 + 웹 UI 를 한 번에",
    license="TODO",
)
