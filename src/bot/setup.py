import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'bot'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (
            os.path.join('share', package_name, 'launch'),
            glob('launch/*.launch.py') + glob('launch/*.py'),
        ),
    ],
    install_requires=['setuptools', 'pyserial'],
    zip_safe=True,
    maintainer='apollo930',
    maintainer_email='adityau930@gmail.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'obj_sel = bot.obj_sel:main',
            'obj_det = bot.obj_det:main',
            'obj_search = bot.obj_search:main',
            'obj_follow = bot.obj_follow:main',
            'distance = bot.distance:main',
            'robo_control = bot.robo_control:main',
        ],
    },
)
