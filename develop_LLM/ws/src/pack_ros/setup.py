from setuptools import setup

package_name = "pack_ros"
setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[("share/ament_index/resource_index/packages", ["resource/" + package_name]),
                ("share/" + package_name, ["package.xml"])],
    install_requires=["setuptools"],
    zip_safe=True,
    description="새 구조 ROS 노드 (S6)",
    license="TODO",
    tests_require=["pytest"],
    entry_points={"console_scripts": ["node = pack_ros.node:main"]},
)
