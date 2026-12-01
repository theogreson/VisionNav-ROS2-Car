from setuptools import find_packages, setup

package_name = 'sensor_bridge'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools', 'paho-mqtt'],
    zip_safe=True,
    maintainer='theogreson',
    maintainer_email='theogreson@users.noreply.github.com',
    description='MQTT sensor bridge for the PFA autonomous car.',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'sensors = sensor_bridge.sensor_bridge_node:main',
        ],
    },
)
