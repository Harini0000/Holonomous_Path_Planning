from setuptools import find_packages, setup

package_name = 'my_robot_plots'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='harini',
    maintainer_email='srgmharini@gmail.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'plotter = my_robot_plots.plotter_node:main',
            'benchmark = my_robot_plots.benchmark_runner:main'
        ],
    },
)
