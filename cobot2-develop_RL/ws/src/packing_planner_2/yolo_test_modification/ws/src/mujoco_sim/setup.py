import os
from glob import glob

from setuptools import find_packages, setup

package_name = "mujoco_sim"
data = [("share/ament_index/resource_index/packages", ["resource/" + package_name]), ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/config", glob("config/*.yaml"))]
for folder, _, _ in os.walk("assets"):
    files = [f for f in glob(folder + "/*") if os.path.isfile(f)]
    if files:
        data.append((os.path.join("share", package_name, folder), files))

setup(
    name=package_name, version="0.1.0", packages=find_packages(exclude=["test"]), data_files=data,
    install_requires=["setuptools"], zip_safe=False, maintainer="cobot2 team", maintainer_email="todo@todo.todo",
    description="MuJoCo 가상 로봇 · 그리퍼 · 카메라", license="TODO", tests_require=["pytest"],
    entry_points={"console_scripts": ["sim_node = mujoco_sim.sim_node:main"]},
)
