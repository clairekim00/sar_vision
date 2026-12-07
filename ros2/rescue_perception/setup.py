from setuptools import find_packages, setup

package_name = 'rescue_perception'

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
    description='요구조자 탐지(YOLO)와 임무 상태 머신',
    license='MIT',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'victim_detector_node = rescue_perception.victim_detector_node:main',
            'mission_manager_node = rescue_perception.mission_manager_node:main',
        ],
    },
)
