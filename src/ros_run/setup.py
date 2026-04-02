from setuptools import find_packages, setup

package_name = 'ros_run'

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
    maintainer='hawkbot',
    maintainer_email='hawkbot@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'test_one=ros_run.test_one:main',
            'test_two=ros_run.test_two:main',
            'test_three=ros_run.test_three:main',
            'teleop_key=ros_run.teleop_key:main',
            'test_four=ros_run.test_four:main',
            'test_five=ros_run.test_five:main',
            'test_six=ros_run.test_six:main',
        ],
    },
)
