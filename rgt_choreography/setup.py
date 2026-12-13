from glob import glob
from setuptools import find_packages, setup

setup(
    name='rgt_choreography', version='0.1.0', packages=find_packages(),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/rgt_choreography']),
        ('share/rgt_choreography', ['package.xml']),
        ('share/rgt_choreography/launch', glob('launch/*.launch.py')),
        ('share/rgt_choreography/examples', glob('examples/*.json')),
        ('share/rgt_choreography/layouts', glob('layouts/*.json')),
    ],
    install_requires=['setuptools'], tests_require=['pytest'], zip_safe=True,
    maintainer='Alexander Minor', maintainer_email='alexander@minor.pw',
    description='Mock cell choreography editor and player', license='BSD-3-Clause',
    entry_points={'console_scripts': [
        'editor = rgt_choreography.node:main',
        'play = rgt_choreography.node:play_main',
        'play_simple = rgt_choreography.simple_player:main',
        'check_playback = rgt_choreography.playback_limits:main',
    ]},
)
