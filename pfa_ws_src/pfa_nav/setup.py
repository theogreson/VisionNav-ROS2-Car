from setuptools import setup


package_name = 'pfa_nav'

setup(
    name=package_name,
    version='0.1.0',
    packages=[],
    data_files=[
        ('share/ament_index/resource_index/packages',
         ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/pfa.launch.py']),
        ('share/' + package_name + '/config', ['config/nav2_params.yaml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='theogreson',
    maintainer_email='theogreson@users.noreply.github.com',
    description='Launch files and Nav2 configuration for the PFA autonomous car.',
    license='Apache-2.0',
)
