from setuptools import find_packages, setup

package_name = 'robot_hardware'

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
    maintainer='ubuntu',
    maintainer_email='ubuntu@todo.todo',
    description='Package điều khiển phần cứng robot',
    license='Apache License 2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'real_robot_node = robot_hardware.real_robot_node:main',
            'collection_node = robot_hardware.collection_node:main',
            'pc_filter_node = robot_hardware.pc_filter_node:main',
            'manual_calib_node = robot_hardware.manual_calib_node:main',
        ],
    },
)