from setuptools import find_packages, setup

package_name = 'rescue_localization'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='claire',
    maintainer_email='340495484+clairekim00@users.noreply.github.com',
    description='EKF(엔코더+IMU)와 직접 구현한 스캔 정합 SLAM 노드',
    license='MIT',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'ekf_node = rescue_localization.ekf_node:main',
            'custom_slam_node = rescue_localization.custom_slam_node:main',
        ],
    },
)
