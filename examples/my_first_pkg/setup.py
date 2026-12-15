from glob import glob

from setuptools import find_packages, setup

package_name = 'my_first_pkg'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/rviz', glob('rviz/*.rviz')),
    ],
    package_data={'': ['py.typed']},
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Ambarish G K',
    maintainer_email='ambarishgk@gmail.com',
    description='Beginner examples: publisher, subscriber, service, and a TF broadcaster.',
    license='MIT',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'talker = my_first_pkg.publisher:main',
            'listener = my_first_pkg.subscriber:main',
            'add_two_ints_server = my_first_pkg.add_two_ints_server:main',
            'add_two_ints_client = my_first_pkg.add_two_ints_client:main',
            'frame_broadcaster = my_first_pkg.frame_broadcaster:main',
        ],
    },
)
