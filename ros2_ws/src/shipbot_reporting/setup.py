from setuptools import setup

package_name = 'shipbot_reporting'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name, f'{package_name}.test'],
    data_files=[
        ('share/ament_index/resource_index/packages',
         ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    author='Ignazio De Santis',
    author_email='ignaziodesantisofficial@gmail.com',
    maintainer='Ignazio De Santis',
    maintainer_email='ignaziodesantisofficial@gmail.com',
    description='Finding logging and maintenance-report generation for ShipBotSim',
    license='MIT',
    entry_points={
        'console_scripts': [
            'report_manager=shipbot_reporting.report_manager_node:main',
        ],
    },
)
