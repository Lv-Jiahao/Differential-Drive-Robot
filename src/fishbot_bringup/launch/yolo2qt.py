from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, ExecuteProcess
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    # 获取realsense2_camera包的路径
    realsense_launch_dir = get_package_share_directory('realsense2_camera')
    
    # 1. 启动RealSense D435相机
    realsense_camera = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(realsense_launch_dir, 'launch', 'rs_launch.py')
        ),
        launch_arguments={
            'align_depth.enable': 'true',
            'enable_color': 'true',
            'enable_depth': 'true',
        }.items()
    )
    
    # 2. 启动YOLO检测节点
    yolo_detection_node = Node(
        package='yolo_detection',
        executable='yolo_detection_node',
        name='yolo_detection_node',
        output='screen',
        parameters=[{
            # 如果有参数可以在这里添加
        }]
    )
    
    # 3. 启动Qt GUI界面
    robot_gui_node = Node(
        package='robot_gui',
        executable='robot_gui',
        name='robot_gui',
        output='screen',
        parameters=[{
            # 如果有参数可以在这里添加
        }]
    )
    
    # 返回LaunchDescription
    return LaunchDescription([
        realsense_camera,
        yolo_detection_node,
        robot_gui_node,
    ])