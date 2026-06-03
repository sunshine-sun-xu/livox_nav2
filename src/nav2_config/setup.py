import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'nav2_config'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        # 安装 launch 文件
        (os.path.join('share', package_name, 'launch'), glob(os.path.join('launch', '*.py'))),
        # 安装 yaml 配置文件
        (os.path.join('share', package_name, 'config'), glob('*.yaml')),
    ],

    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='hust-craic',
    maintainer_email='hust-craic@todo.todo',
    description='TODO: Package description',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
        ],
    },
)

