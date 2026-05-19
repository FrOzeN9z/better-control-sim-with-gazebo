from setuptools import setup

package_name = 'arm_control'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/arm_control.launch.py']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    entry_points={
        'console_scripts': [
            'trajectory_server = arm_control.trajectory_server:main',
            'shape_drawer = arm_control.shape_drawer:main',
            'joint_commander = arm_control.joint_commander:main',
        ],
    },
)
