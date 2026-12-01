from glob import glob

from setuptools import find_packages, setup

package_name = 'warehouse_nav'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/maps', glob('maps/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Aayush Grover',
    maintainer_email='you@example.com',
    description='SLAM, localization, navigation and missions for the warehouse robot',
    license='MIT',
    entry_points={
        'console_scripts': [
            'map_explorer = warehouse_nav.map_explorer:main',
            'save_map = warehouse_nav.map_explorer:save_map_main',
            'mission_manager = warehouse_nav.mission_manager:main',
            'mission = warehouse_nav.mission_cli:main',
        ],
    },
)
