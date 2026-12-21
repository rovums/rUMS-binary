import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'image_node'

# Collect weights files using relative paths
weights_spearhead = glob('weights/spearhead/*') if os.path.isdir('weights/spearhead') else []
weights_spearhead2 = glob('weights/spearhead2/*') if os.path.isdir('weights/spearhead2') else []
weights_spearhead3 = glob('weights/spearhead3/*') if os.path.isdir('weights/spearhead3') else []
weights_kfs = glob('weights/kfs/*') if os.path.isdir('weights/kfs') else []
weights_kfs2 = glob('weights/kfs2/*') if os.path.isdir('weights/kfs2') else []
weights_kfs3 = glob('weights/kfs3/*') if os.path.isdir('weights/kfs3') else []

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ] + (
        [(os.path.join('share', package_name, 'weights', 'spearhead'), weights_spearhead)]
        if weights_spearhead else []
    ) + (
        [(os.path.join('share', package_name, 'weights', 'spearhead2'), weights_spearhead2)]
        if weights_spearhead2 else []
    ) + (
        [(os.path.join('share', package_name, 'weights', 'spearhead3'), weights_spearhead3)]
        if weights_spearhead3 else []
    ) + (
        [(os.path.join('share', package_name, 'weights', 'kfs'), weights_kfs)]
        if weights_kfs else []
    ) + (
        [(os.path.join('share', package_name, 'weights', 'kfs2'), weights_kfs2)]
        if weights_kfs2 else []
    ) + (
        [(os.path.join('share', package_name, 'weights', 'kfs3'), weights_kfs3)]
        if weights_kfs3 else []
    ),
    install_requires=['setuptools', 'ament-index-python'],
    zip_safe=True,
    maintainer='rr-abu-hero',
    maintainer_email='krai.abuhero@ums.ac.id',
    description='YOLO Detection - Spearhead & KFS',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'spearhead = image_node.detectSpearhead:main',
            'kfs = image_node.detectKfs:main',
            'aruco = image_node.detectAruco:main',
        ],
    },
)
