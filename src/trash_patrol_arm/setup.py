from setuptools import find_packages, setup

package_name = 'trash_patrol_arm'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='骆裕彬',
    maintainer_email='yubin0813@users.noreply.github.com',
    description='机械臂真机实现：对接 IF-08/09/10，驱动天轶2.5左臂抓取',
    license='Proprietary',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'arm_node = trash_patrol_arm.arm_node:main',
        ],
    },
)
