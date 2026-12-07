from glob import glob

from setuptools import find_packages, setup

package_name = "packing_planner"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/config", glob("config/*.yaml") + glob("config/*.json")),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="packing-team",
    maintainer_email="team@example.com",
    description="음성 기반 협동로봇 포장 시스템 - 계획 파트",
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "planner = packing_planner.packing_planner_node:main",
            "fake_perception = packing_planner.sim_nodes:perception_main",   # 시험용
            "fake_pack = packing_planner.sim_nodes:pack_main",               # 시험용
            "confirm_popup = packing_planner.plan_confirm_popup:main",       # 계획 확인 팝업 (네 / 아니오)
        ],
    },
)
