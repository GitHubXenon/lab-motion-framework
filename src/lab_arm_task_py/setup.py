from setuptools import find_packages, setup

package_name = 'lab_arm_task_py'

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
    maintainer='Project Maintainer',
    maintainer_email='replace-with-your-email@example.com',
    description='Python rclpy interface for the lab_arm_task_3d ROS 2 task framework.',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'task_client = lab_arm_task_py.task_client:main',
        ],
    },
)
