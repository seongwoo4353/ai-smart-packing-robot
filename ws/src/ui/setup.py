import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'ui'

setup(
    name=package_name,
    version='0.0.1',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'static'), glob('ui/static/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='cobot2 team',
    maintainer_email='todo@todo.todo',
    description='Phase 1 간이 웹 UI (FastAPI)',
    license='TODO',
    entry_points={
        'console_scripts': [
            'web_ui = ui.web_ui:main',
            'announcer = ui.announcer_node:main',
        ],
    },
)
