from glob import glob
from setuptools import setup

package_name = 'writer_hw'
setup(
    name=package_name,
    version='1.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/urdf', glob('urdf/*.xacro')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Living Map team',
    maintainer_email='team@example.com',
    description='Living Map Writer robot - real hardware',
    license='MIT',
    entry_points={'console_scripts': [
        'base_bridge = writer_hw.base_bridge:main',
        'gas_events = writer_hw.gas_events:main',
        'radio_tx = writer_hw.radio_tx:main',
    ]},
)
