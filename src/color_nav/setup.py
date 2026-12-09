from setuptools import setup
import os
from glob import glob

package_name = 'color_nav'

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
        (os.path.join('share', package_name, 'worlds'),
         glob('worlds/*.world')),
        (os.path.join('share', package_name, 'models', 'red_ball'),
         glob('models/red_ball/*')),
    ],

    install_requires=['setuptools'],
    zip_safe=True,

    maintainer='Aditya',
    maintainer_email='aditya@example.com',

    description='ROS2 Color Based Object Search and Navigation',
    license='Apache-2.0',

    entry_points={
        'console_scripts': [
            'color_search = color_nav.color_search_node:main',
            'overhead_detector = color_nav.overhead_detector:main',
            'ball_navigator = color_nav.ball_navigator_node:main',
        ],
    },
)
