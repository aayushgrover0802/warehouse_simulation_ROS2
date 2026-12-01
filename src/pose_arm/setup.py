from setuptools import find_packages, setup

package_name = 'pose_arm'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', [
            'launch/pose_arm.launch.py',
            'launch/fake_demo.launch.py',
        ]),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Aayush Grover',
    maintainer_email='you@example.com',
    description='Pose-controlled simulated Panda arm',
    license='MIT',
    entry_points={
        'console_scripts': [
            'camera_node = pose_arm.camera_node:main',
            'pose_estimator_node = pose_arm.pose_estimator_node:main',
            'arm_mapper_node = pose_arm.arm_mapper_node:main',
            'panda_sim_node = pose_arm.panda_sim_node:main',
            'fake_keypoints_node = pose_arm.fake_keypoints_node:main',
        ],
    },
)
