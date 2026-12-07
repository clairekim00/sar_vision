from glob import glob

from setuptools import find_packages, setup

package_name = 'rescue_bringup'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/rviz', glob('rviz/*.rviz')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='claire',
    maintainer_email='340495484+clairekim00@users.noreply.github.com',
    description='Unity/sim2d 브리지, 통합 실행(launch), EKF·RViz2 설정',
    license='MIT',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'unity_bridge_node = rescue_bringup.unity_bridge_node:main',
        ],
    },
)
