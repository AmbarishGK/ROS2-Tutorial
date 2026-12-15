from setuptools import find_packages, setup

package_name = 'interfaces_demo'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    package_data={'': ['py.typed']},
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Ambarish G K',
    maintainer_email='ambarishgk@gmail.com',
    description='Nodes that use the custom interfaces from my_interfaces.',
    license='MIT',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'num_publisher = interfaces_demo.num_publisher:main',
            'add_three_ints_server = interfaces_demo.add_three_ints_server:main',
        ],
    },
)
