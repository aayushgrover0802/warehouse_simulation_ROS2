from setuptools import find_packages, setup

package_name = 'warehouse_sim'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Aayush Grover',
    maintainer_email='you@example.com',
    description='PyBullet warehouse mobile manipulator simulator',
    license='MIT',
    entry_points={
        'console_scripts': [
            'warehouse_sim_node = warehouse_sim.sim_node:main',
            'make_gt_map = warehouse_sim.gt_map:main',
        ],
    },
)
