import os
from glob import glob
from setuptools import find_packages, setup
package_name = 'mobile_robot'
setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        
        (os.path.join('share', package_name), glob('launch/*')),
        (os.path.join('share', package_name, 'model'), glob('model/*')),
        (os.path.join('share', package_name, 'parameters'), glob('parameters/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='harris',
    maintainer_email='haris9873@gmail.com',
    description='Mobile robot simulation package',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
        'controller_final = mobile_robot.robot_final:main',], #define publisher file to run, here test_robot and main function
    },
)