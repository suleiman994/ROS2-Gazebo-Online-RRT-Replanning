from setuptools import find_packages, setup

package_name = 'online_rrt_replanning'

setup(
    name=package_name,
    version='0.0.1',
    packages=find_packages(),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='suleiman',
    maintainer_email='sulimanthyabat1994@gmail.com',
    description='Online RRT replanning with user-defined goals and obstacles in Gazebo',
    license='MIT',
    entry_points={
        'console_scripts': [
            'online_rrt_replanner = online_rrt_replanning.online_rrt_replanner:main',
        ],
    },
)
