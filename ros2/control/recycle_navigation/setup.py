from glob import glob

from setuptools import find_packages, setup

package_name = 'recycle_navigation'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
        ('share/' + package_name + '/config',
            glob('config/*.yaml') + glob('config/*.xml') + glob('config/*.rviz')),
        # 실물 SLAM 지도 (map 인자 기본값)
        ('share/' + package_name + '/config/real/map', glob('config/real/map/*')),
    ],
    package_data={'': ['py.typed']},
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='pa16',
    maintainer_email='pa16@todo.todo',
    description='Nav2 저장 지도 주행',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'scan_filter = recycle_navigation.scan_filter:main',
            'footprint_marker = recycle_navigation.footprint_marker:main',
            'auto_localize = recycle_navigation.auto_localize:main',
            'wifi_relay = recycle_navigation.wifi_relay:main',
            'nav_bridge = recycle_navigation.nav_bridge:main',
            'scan_items = recycle_navigation.scan_items:main',
            'amcl_refine = recycle_navigation.amcl_refine:main',
        ],
    },
)
