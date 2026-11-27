from glob import glob

from setuptools import find_packages, setup

package_name = "pack_control_sim"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml", "README.md"]),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
        ("share/" + package_name + "/rviz", glob("rviz/*.rviz")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="packing-team",
    maintainer_email="team@example.com",
    description="계획 → 제어 /pack 시뮬레이션 (RViz · 두산 virtual)",
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "pack_sim_server = pack_control_sim.pack_sim_server:main",
            "send_order = pack_control_sim.send_order:main",
        ],
    },
)
