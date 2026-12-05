from setuptools import find_packages, setup

package_name = 'sign_reader'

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
    description='Robo guide dog: sign_reader',
    license='MIT',
    entry_points={
        'console_scripts': [
            'sign_reader = sign_reader.sign_reader_node:main',
            'camera = sign_reader.camera_node:main',
        ],
    },
)
