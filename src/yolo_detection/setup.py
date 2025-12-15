from setuptools import setup
import os
from glob import glob

package_name = 'yolo_detection'

setup(
    name=package_name,
    version='0.0.1',
    packages=[package_name],
    data_files=[
        # 包资源索引
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        
        # package.xml
        ('share/' + package_name, ['package.xml']),
        
        (os.path.join('share', package_name, 'models'),
            glob(os.path.join('models', '*.pt'))),  # 包含所有 .pt 文件
        
        # # Launch 文件
        # (os. path.join('share', package_name, 'launch'),
        #     glob(os.path.join('launch', '*.launch. xml'))),
        
        # # 配置文件
        # (os. path.join('share', package_name, 'config'),
        #     glob(os.path.join('config', '*.yaml'))),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='haney',
    maintainer_email='ljh354114513@163.com',
    description='YOLO Object Detection with ROS2 and D435 Camera',
    license='Apache License 2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'yolo_detection_node=yolo_detection.yolo_detection_node:main'
        ],
    },
)