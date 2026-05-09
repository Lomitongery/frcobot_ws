import os
from glob import glob
from setuptools import setup, find_packages

package_name = 'tetris_control'

setup(
    name=package_name,
    version='0.0.0',
    # 修改这一行，让它自动找到所有子文件夹（包括 fairino）
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        # 核心修复点：确保路径拼接没有多余的斜杠，且 glob 能匹配到文件
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='xia',
    maintainer_email='3218568769@qq.com',
    description='Tetris control package for FR5',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'motion_control_node = tetris_control.motion_control_node:main',
            'task_planner_node = tetris_control.task_planner_node:main',
        ],
    },
)