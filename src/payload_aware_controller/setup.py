from setuptools import find_packages, setup

package_name = 'payload_aware_controller'

setup(
    name=package_name,
    version='0.0.0',

    packages=find_packages(exclude=['test']),

    data_files=[
        (
            'share/ament_index/resource_index/packages',
            ['resource/' + package_name]
        ),
        (
            'share/' + package_name,
            ['package.xml']
        ),
        (
            'share/' + package_name + '/launch',
            ['launch/payload_aware.launch.py']
        ),
        (
            'share/' + package_name + '/config',
            ['config/payload_sensor.yaml']
        ),
    ],

    install_requires=['setuptools'],

    zip_safe=True,

    maintainer='s',
    maintainer_email='m.santhosh0804@gmail.com',

    description='Payload aware AMR controller',

    license='TODO: License declaration',

    extras_require={
        'test': [
            'pytest',
        ],
    },

    entry_points={
        'console_scripts': [
            'state_estimator = payload_aware_controller.state_estimator:main',
            'adaptive_controller = payload_aware_controller.adaptive_controller:main',
            'wheel_state_estimator = payload_aware_controller.wheel_state_estimator:main',
            'payload_sensor = payload_aware_controller.payload_sensor:main',
            'validation_logger = payload_aware_controller.validation_logger:main',
            'cmd_vel_adapter = payload_aware_controller.cmd_vel_adapter:main',
        ],
    },
)