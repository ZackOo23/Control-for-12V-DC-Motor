from setuptools import find_packages, setup

package_name = 'mc3_motor_control'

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
    maintainer='mcr2',
    maintainer_email='mcr2@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
	    'setpoint_node = mc3_motor_control.setpoint_node:main',
            'pid_node = mc3_motor_control.pid_node:main',
            'serial_bridge_node = mc3_motor_control.serial_bridge_node:main',
        ],
    },
)
