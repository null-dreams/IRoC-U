from setuptools import setup
import os
from glob import glob

package_name = 'ascend_autonomy'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name, package_name + '.utils'],
    data_files=[
        ('share/ament_index/resource_index/packages',
         ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py'))
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Team ICE BREAKER',
    maintainer_email='agneeva0705@gmail.com',
    description='IRoC-U Autonomy Package',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'mission_control = ascend_autonomy.mission_control:main',
            'perception = ascend_autonomy.perception:main',
            'vio_bridge = ascend_autonomy.utils.coordinate_tf:main',
        ],
    },
)