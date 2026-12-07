from setuptools import find_packages, setup

package_name = 'rescue_navigation'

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
    description='경계 탐색 + 전역 경로 계획, 궤도형 DWA 지역 제어',
    license='MIT',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'custom_planner_node = rescue_navigation.custom_planner_node:main',
            'custom_dwa_node = rescue_navigation.custom_dwa_node:main',
        ],
    },
)
