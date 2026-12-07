from setuptools import find_packages, setup

package_name = "pack_core"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="cobot2 team",
    maintainer_email="todo@todo.todo",
    description="새 구조 (pack_core), 설계 docs/설계/새구조_설계.html",
    license="TODO",
    tests_require=["pytest"],
    entry_points={"console_scripts": []},
)
