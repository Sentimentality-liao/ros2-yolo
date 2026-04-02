from setuptools import find_packages, setup

package_name = 'camera_ros'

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
            "camera_ros=camera_ros.camera_ros:main",
            "test=camera_ros.test:main",
            "photo=camera_ros.photo:main",
            "test_to_photo=camera_ros.test_to_photo:main",
            "waste=camera_ros.waste:main",
        ],
    },
)
