from setuptools import find_packages, setup

package_name = "db_server"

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
    description="MongoDB · 온톨로지 DB 노드 (/ontology/dict)",
    license="TODO",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "db_server = db_server.db_server_node:main",
        ],
    },
)
