from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'gui_pkg'

# Collect HTML files using relative path
html_files = glob(os.path.join(package_name, '*.html'))

# Collect launch files
launch_files = glob(os.path.join('launch', '*.py'))

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ] + (
        [(os.path.join('share', package_name), html_files)]
        if html_files else []
    ) + (
        [(os.path.join('share', package_name, 'launch'), launch_files)]
        if launch_files else []
    ),
    install_requires=['setuptools', 'flask', 'flask-socketio', 'pyserial', 'opencv-python', 'ultralytics', 'torch'],
    zip_safe=True,
    maintainer='rr-abu-hero',
    maintainer_email='krai.abuhero@ums.ac.id',
    description='Robot Unified Dashboard - Lidar & YOLO Integration',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'dashboard = gui_pkg.robot_dashboard:main',
            'stm32_bridge = gui_pkg.stm32_bridge:main',
            'arena_gui = gui_pkg.r2_arena_gui:main',
            'r2_test_gui = gui_pkg.r2_test_gui:main',
        ],
    },
)
