from glob import glob

from setuptools import find_packages, setup

package_name = 'robot_control'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        # 설정 파일: 코드 수정 없이 이 파일만 고치고 노드를 다시 실행한다
        ('share/' + package_name + '/config', glob('config/*.yaml') + glob('config/*.rviz')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='rokey',
    maintainer_email='ysm0066@gmail.com',
    description='⑤ 동작 제어: Doosan M0609 + RG2 집기 · 놓기',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            # 집기 시험: 과자를 집어 들었다가 같은 자리에 내려놓기
            'pick_test = robot_control.pick_test:main',
            # home 으로만 이동
            'go_home = robot_control.tools:go_home_main',
            # 자세마다 해 공간 0 ~ 7 역기구학 확인 (로봇 안 움직임)
            'ik_check = robot_control.tools:ik_check_main',
            # 계획 /pack 액션 서버: 적재 계획을 순서대로 실행 (기본 dry_run=true)
            'pack_server = robot_control.pack_server:main',
            # 실물 쥐기 측정 (찌그러지는 힘 · 힘 보정 · 마찰 · 흔들기 미끄러짐), 기본 dry_run=true
            'grip_measure = robot_control.grip_measure:main',
        ],
    },
)
