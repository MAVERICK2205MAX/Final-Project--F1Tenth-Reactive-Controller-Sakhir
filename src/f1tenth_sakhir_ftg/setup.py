from glob import glob
import os
from setuptools import setup

package_name = 'f1tenth_sakhir_ftg'

setup(
    name=package_name,
    version='1.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'urdf'), glob('urdf/*.xacro')),
        (os.path.join('share', package_name, 'rviz'), glob('rviz/*.rviz')),
        (os.path.join('share', package_name, 'maps'), glob('maps/*')),
        (os.path.join('share', package_name, 'scripts'), glob('scripts/*.sh')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ISLAM KAZI MD MAJHARUL',
    maintainer_email='student@f1tenth.local',
    description='Reactive Follow-the-Gap controller, 4-agent simulator bridge, lap timer HUD, and Sakhir competition challenges.',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'multi_agent_gym_bridge = f1tenth_sakhir_ftg.multi_agent_gym_bridge:main',
            'ftg_controller = f1tenth_sakhir_ftg.ftg_controller_node:main',
            'lap_timer_hud = f1tenth_sakhir_ftg.lap_timer_hud_node:main',
            'sakhir_visualizer = f1tenth_sakhir_ftg.sakhir_visualizer_node:main',
            'competition_manager = f1tenth_sakhir_ftg.competition_manager:main',
        ],
    },
)
