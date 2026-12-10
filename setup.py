import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'tour_guide'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='sumr0004',
    maintainer_email='sumr0004@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'marker_tracker = tour_guide.marker_tracker:main',
            'follow_node = tour_guide.follow_node:main',
            'route_recorder = tour_guide.route_recorder:main',
            'route_replay = tour_guide.route_replay:main',
            'nav_startup = tour_guide.nav_startup:main'
        ],
    },
)
