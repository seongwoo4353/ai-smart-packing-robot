from glob import glob

from setuptools import find_packages, setup

package_name = "integration_mock"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/config", glob("config/*.json")),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="cobot2 team",
    maintainer_email="todo@todo.todo",
    description="통합 테스트용 가짜(mock) 노드",
    license="TODO",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "mock_perception = integration_mock.mock_perception:main",
            "mock_db = integration_mock.mock_db:main",
            "mock_control = integration_mock.mock_control:main",
            "fake_order = integration_mock.fake_order:main",
        ],
    },
)
