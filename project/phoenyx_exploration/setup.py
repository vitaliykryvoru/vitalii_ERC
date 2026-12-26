from setuptools import setup
from glob import glob
import os

package_name = 'phoenyx_exploration'

setup(
    name=package_name,
    version='0.0.1',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
         ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'),
         glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'),
         glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Vitalii',
    maintainer_email='vitalii@example.com',
    description='Autonomous frontier exploration for Phoenyx-I',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'exploration_manager = phoenyx_exploration.exploration_manager:main',
            'boundary_velocity_guard = phoenyx_exploration.boundary_velocity_guard:main',
            'decision_analyzer = phoenyx_exploration.decision_analyzer:main',
        ],
    },
)
