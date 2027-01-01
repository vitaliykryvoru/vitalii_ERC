from glob import glob
import os

from setuptools import setup

package_name = 'phoenyx_exploration'

setup(
    name=package_name,
    version='0.0.2',
    packages=[package_name],
    data_files=[
        # Реєструємо пакет у системі пошуку пакетів ament.
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        # Встановлюємо опис пакета та всі launch-файли з розширенням .launch.py.
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        # Встановлюємо конфігурації Exploration Manager та Nav2.
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Vitalii',
    maintainer_email='vitalii@example.com',
    description='LiDAR-constrained autonomous exploration for Phoenyx-I',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            # У новій архітектурі окремим ROS-вузлом є лише Exploration Manager.
            'exploration_manager = phoenyx_exploration.exploration_manager:main',
        ],
    },
)
