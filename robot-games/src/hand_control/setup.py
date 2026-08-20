from setuptools import setup

package_name = 'hand_control'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='robot-games',
    maintainer_email='dev@local',
    description='天轶2 因时灵巧手控制包(机器人运动会·灵巧手专项赛)',
    license='MIT',
    entry_points={
        'console_scripts': [
            # 用法: ros2 run hand_control hand -- --side right probe
            'hand = hand_control.hand_cli:main',
        ],
    },
)
