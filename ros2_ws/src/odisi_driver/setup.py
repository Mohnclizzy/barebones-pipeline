from setuptools import setup

package_name = 'odisi_driver'

setup(
    name=package_name,
    version='0.0.1',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/odisi_driver.launch.py']),
        ('share/' + package_name + '/config', ['config/params.yaml']),
    ],
    install_requires=['setuptools', ],
    zip_safe=True,
    maintainer='Your Name',
    maintainer_email='you@example.com',
    description='Luna ODiSI OMSP TCP client → ROS 2 publishers',
    license='MIT',
    # tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'driver = odisi_driver.driver_node:main',
            'live_plot_last30cm = odisi_driver.live_plot_last30cm:main',
            'strain_display_last30cm = odisi_driver.strain_display_last30cm:main',
            'live_shape_plot = odisi_driver.live_shape_plot:main',
            'shape_average_plotter = odisi_driver.shape_average_plotter:main',
        ],
    },
)
