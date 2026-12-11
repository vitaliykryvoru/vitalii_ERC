from setuptools import setup, find_packages

package_name = 'robot_control'

setup(
    name=package_name,
    version='0.0.0',

    packages=find_packages(exclude=['test']),

    data_files=[
        (
            'share/ament_index/resource_index/packages',
            ['resource/' + package_name]
        ),
        (
            'share/' + package_name,
            ['package.xml']
        ),
    ],

    install_requires=['setuptools'],
    zip_safe=True,

    maintainer='vitalii_jpl',
    maintainer_email='vitaliy.kryvoru@gmail.com',

    description='ROS 2 robot brain controller',
    license='TODO',

    tests_require=['pytest'],

    entry_points={
        'console_scripts': [
            'robot_brain = robot_control.robot_brain:main',
        ],
    },
)