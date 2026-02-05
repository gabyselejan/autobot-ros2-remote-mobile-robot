import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'autobot_guard'
launch_files = glob(os.path.join('launch', '*.launch.py'))

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
    ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
    ('share/' + package_name, ['package.xml']),
    (os.path.join('share', package_name, 'launch'), launch_files),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='gabuel',
    maintainer_email='gabuel@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
    'console_scripts': [
        'safety_guard = autobot_guard.safety_guard:main',
        'mode_mux = autobot_guard.mode_mux:main',
        'autopilot = autobot_guard.autopilot_node:main',
        'wasd_controller = autobot_guard.wasd_controller:main',
        'wall_follower = autobot_guard.wall_follower_node:main',

    ],
    },

)
