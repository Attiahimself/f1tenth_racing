from setuptools import setup

package_name = 'follow_the_gap'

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
    description='Milestone 2: reactive obstacle avoidance via the Follow-the-Gap algorithm',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'follow_the_gap_node = follow_the_gap.follow_the_gap_node:main',
            'reactive_nav_node = follow_the_gap.reactive_nav_node:main',
        ],
    },
)
