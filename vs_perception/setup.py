import os
from glob import glob
from setuptools import setup

package_name = 'vs_perception'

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
    description='카메라 영상에서 특징점 검출',
    license='MIT',
    entry_points={
        'console_scripts': [
            'feature_detector = vs_perception.feature_detector:main',
        ],
    },
)
