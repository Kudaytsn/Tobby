from setuptools import find_packages, setup

package_name = 'guide_nav'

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
    description='Robo guide dog: guide_nav',
    license='MIT',
    entry_points={
        'console_scripts': [
            'guide_nav = guide_nav.guide_nav_node:main',
            'route = guide_nav.route_node:main',
        ],
    },
)
