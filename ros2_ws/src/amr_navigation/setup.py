from setuptools import setup

package_name = 'amr_navigation'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', ['config/waypoints.yaml', 'config/nav2_real_overrides.yaml',
                                                 'config/stop_error_sheet.template.csv']),
        ('share/' + package_name + '/launch', ['launch/real_navigation.launch.py']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='SMART-LOGISTICS AMR',
    maintainer_email='waterhyunsu@gmail.com',
    description='Navigation and localization integration.',
    license='TODO',
    tests_require=['pytest'],
)
