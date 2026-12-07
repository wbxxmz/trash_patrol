from setuptools import setup

package_name = 'trash_patrol_nav'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
         ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', ['config/places.yaml']),
        ('share/' + package_name + '/launch',
         ['launch/nav_manager.launch.py']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='wbxxmz',
    maintainer_email='293813371+wbxxmz@users.noreply.github.com',
    description='trash-patrol 导航状态机与接口适配层',
    license='Proprietary',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'nav_manager = trash_patrol_nav.nav_manager:main',
        ],
    },
)
