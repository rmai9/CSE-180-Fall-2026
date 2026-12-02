from setuptools import setup

package_name = 'detector'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='root',
    maintainer_email='root@todo.todo',
    description='Person detector for the warehouse search',
    license='TODO: License declaration',
    entry_points={
        'console_scripts': [
            'detector = detector.detector_node:main',
        ],
    },
)
