from setuptools import find_packages, setup

package_name = 'can_interface'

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
    maintainer='mtakasago',
    maintainer_email='takasago_marika@global.kawasaki.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'tamagawa_imu_conv = can_interface.tamagawa_imu_conv:main',
        ],
    },
)
