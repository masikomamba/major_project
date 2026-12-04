"""Install script for the tour_guide_tb4 package (ament_python)."""

from glob import glob
import os

from setuptools import find_packages, setup

package_name = 'tour_guide_tb4'


def share(folder, pattern):
    """Return a data_files entry that installs folder/pattern into share/."""
    return (os.path.join('share', package_name, folder), glob(os.path.join(folder, pattern)))


setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        share('launch', '*.launch.py'),
        share('behavior_trees', '*.xml'),
        share('config', '*.yaml'),
        share('maps', '*'),
        share('worlds', '*.sdf'),
        share('rviz', '*.rviz'),
        share('web', '*.html'),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Jayce Easter',
    maintainer_email='jayce.easter@ou.edu',
    description='Hybrid tour guide TurtleBot 4 (CS 4023/5023 major project).',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'tour_controller = tour_guide_tb4.tour_controller:main',
            'safety_layer = tour_guide_tb4.safety_layer:main',
            'voice_command = tour_guide_tb4.voice_command:main',
            'voice_eval = tour_guide_tb4.voice_command:eval_main',
            'web_panel = tour_guide_tb4.web_panel:main',
            'plan_tour = tour_guide_tb4.plan_tour:main',
            'leg_stats = tour_guide_tb4.speed_log:main',
        ],
    },
)
