from setuptools import setup

package_name = 'trash_patrol_adapter'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
         ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', ['config/adapter.yaml']),
        ('share/' + package_name + '/launch',
         ['launch/adapter.launch.py']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='wbxxmz',
    maintainer_email='293813371+wbxxmz@users.noreply.github.com',
    description='trash-patrol 集成适配层：平台 REST → 契约 IF-03/04/05',
    license='Proprietary',
    entry_points={
        'console_scripts': [
            'adapter_node = trash_patrol_adapter.adapter_node:main',
        ],
    },
)
