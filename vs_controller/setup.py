import os
from glob import glob
from setuptools import setup

package_name = 'vs_controller'

setup(
    name=package_name,
    version='0.0.1',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='TODO',
    maintainer_email='todo@todo.com',
    description='IBVS 제어기 (이미지 자코비안 → 관절 속도)',
    license='MIT',
    entry_points={
        'console_scripts': [
            'ibvs_controller = vs_controller.ibvs_controller:main',
        ],
    },
)
