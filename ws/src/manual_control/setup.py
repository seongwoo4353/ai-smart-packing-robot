from glob import glob

from setuptools import find_packages, setup

package_name = "manual_control"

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
    maintainer="cobot2 team",
    maintainer_email="todo@todo.todo",
    description="음성 · UI 조작 명령(멈춰 · 취소 · 홈으로 · 직접 교시)을 두산 로봇 서비스로 실행",
    license="TODO",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "manual_control = manual_control.manual_control_node:main",
        ],
    },
)
