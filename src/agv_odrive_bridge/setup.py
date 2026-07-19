from glob import glob

from setuptools import find_packages, setup

package_name = 'agv_odrive_bridge'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/docs', glob('docs/*.md')),
        ('share/' + package_name + '/systemd', glob('systemd/*.service')),
        ('share/' + package_name + '/web', glob('web/*.html')),
        # Lightweight Nav2 BTs (no spin/backup); required by agv_navigation.launch.py.
        ('share/' + package_name + '/behavior_trees', glob('behavior_trees/*.xml')),
        # Boot helper used by agv-mapping-stack.service ExecStartPre.
        ('share/' + package_name + '/scripts', glob('scripts/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='asif',
    maintainer_email='asif1001@gmail.com',
    description='ODrive wheel base bridge replacing linorobot2 micro-ROS on this AGV.',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'mapping_web_server = agv_odrive_bridge.mapping_web_server:main',
            'odrive_base_node = agv_odrive_bridge.odrive_base_node:main',
        ],
    },
)
