import os
from glob import glob

from setuptools import find_packages, setup

package_name = "pack_ui"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    package_data={"pack_ui": ["web/*"]},
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (os.path.join("share", package_name, "web"), glob("pack_ui/web/*")),
    ],
    install_requires=["setuptools"],
    zip_safe=False,
    maintainer="cobot2 team",
    maintainer_email="todo@todo.todo",
    description="새 구조 화면: 흐름도 위 지금 동작 · 개발자 조정 값 (FastAPI)",
    license="TODO",
    tests_require=["pytest"],
    entry_points={"console_scripts": ["server = pack_ui.server:main"]},
)
