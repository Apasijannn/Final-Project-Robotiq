from glob import glob

from setuptools import find_packages, setup

package_name = 'tb3_explorer'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/worlds', glob('worlds/*.sdf')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        # Peta hasil SLAM: simpan ke src/tb3_explorer/maps lalu colcon build ulang.
        ('share/' + package_name + '/maps', glob('maps/*.yaml') + glob('maps/*.pgm')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Tim Final Project',
    maintainer_email='tim@example.com',
    description='TurtleBot3 explorer + SLAM + Nav2 patrol',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'explorer = tb3_explorer.explorer:main',
            'patrol = tb3_explorer.patrol:main',
        ],
    },
)
