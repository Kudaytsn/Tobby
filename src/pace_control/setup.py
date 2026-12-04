from setuptools import find_packages, setup

package_name = 'pace_control'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='doggy team',
    maintainer_email='todo@todo.com',
    description='Robo guide dog: pace_control',
    license='MIT',
    entry_points={
        'console_scripts': [
            'pace_control = pace_control.pace_control_node:main',
            'handle_driver = pace_control.handle_driver_node:main',
            'handle_keyboard = pace_control.handle_keyboard_node:main',
        ],
    },
)
