from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'dlo_feel_data_collection'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        # Include config files
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='your_name',
    maintainer_email='your_email@example.com',
    description='Kinova Data Collection with Bag Recording',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'bag_recorder = dlo_feel_data_collection.bag_recorder:main',
            'data_collection_controller = dlo_feel_data_collection.data_collection_controller:main'
        ],
    },
)