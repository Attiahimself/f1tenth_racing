from setuptools import setup

package_name = 'raceline_recorder'

setup(
    name=package_name,
    version='0.0.1',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='attia',
    maintainer_email='mohamedattia7444@gmail.com',
    description='Milestone 2: records a driven lap\'s odometry as a racing line',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'lap_recorder_node = raceline_recorder.lap_recorder_node:main',
        ],
    },
)
