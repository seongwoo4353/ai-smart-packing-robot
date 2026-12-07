from glob import glob

from setuptools import find_packages, setup

package_name = "system_check"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="cobot2 team",
    maintainer_email="todo@todo.todo",
    description="시스템 점검: 노드 · 서비스 · 토픽 상태와 사람 확인을 /system/health 로 발행",
    license="TODO",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "system_check = system_check.system_check_node:main",
        ],
    },
)
