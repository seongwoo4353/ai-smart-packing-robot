from glob import glob

from setuptools import find_packages, setup

package_name = "packing_looping"
setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    package_data={"packing_looping": ["ui/web/*"]},
    data_files=[("share/ament_index/resource_index/packages", ["resource/" + package_name]),
                ("share/" + package_name, ["package.xml"]),
                ("share/" + package_name + "/config", glob("config/*.json") + glob("config/*.yaml")),
                ("share/" + package_name + "/launch", glob("launch/*.launch.py"))],
    install_requires=["setuptools"],
    zip_safe=False,
    description="새 구조: 감시 루프 + 이벤트 기반 작업 지휘 (독립 패키지)",
    license="TODO",
    tests_require=["pytest"],
    entry_points={"console_scripts": ["node = packing_looping.ros.node:main",
                                    "ui = packing_looping.ui.server:main",
                                    "speaker = packing_looping.ros.speaker:main"]},
)
