from setuptools import find_packages, setup

package_name = 'smart_agv'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/smart_agv/config', ['config/robot_dimensions.yaml']),
        ('share/smart_agv/launch', ['launch/display.launch.py']),
        ('share/smart_agv/launch', ['launch/wheels.launch.py']),
        ('share/smart_agv/rviz', ['rviz/wheels.rviz']),
        ('share/smart_agv/rviz', ['rviz/smart_agv.rviz']),
        ('share/smart_agv/urdf', ['urdf/smart_agv.urdf']),
    ],
    install_requires=['setuptools'],
    zip_safe=False,
    package_data={'smart_agv': ['index.html']},
    maintainer='jetson_orin',
    maintainer_email='jetson_orin@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'test = smart_agv.test:main',
            'ps4_controller = smart_agv.PS4_Controller:main',
            'vesc_control = smart_agv.vesc_controll:main',
            'can_setup = smart_agv.can_setup:main',
            'web_control = smart_agv.web_control:main',
            'vesc_diff_drive = smart_agv.vesc_diff_drive:main',
            'agv_tf = smart_agv.agv_tf:main',
            'wheel_odometry = smart_agv.wheel_odometry:main',
            'wheel_demo = smart_agv.wheel_demo:main',
        ],
    },
)
