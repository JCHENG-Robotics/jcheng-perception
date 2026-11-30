import os
from glob import glob

from setuptools import setup

package_name = 'jcheng_perception_relay'
config_files = sorted(glob(os.path.join('config', '*.yaml')))

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        (
            'share/ament_index/resource_index/packages',
            ['resource/' + package_name],
        ),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'), config_files),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='JCHENG Robotics',
    maintainer_email='maintainer@example.invalid',
    description=(
        'Cross-domain relay: copies the perception uplink compressed frames '
        'from domain 0 to the capability domain 42 without decoding or '
        're-stamping'
    ),
    license='Proprietary',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'uplink_relay = jcheng_perception_relay.node:main',
        ],
    },
)
