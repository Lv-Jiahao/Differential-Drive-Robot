"""
此功能包 主要 把 fishbot_description 功能包的 urdf 转化成静态 tf 发布
"""


import launch
import launch_ros
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
import os

def generate_launch_description():
    # 获取package路径
    fishbot_description_path = get_package_share_directory('fishbot_description')
    fishbot_model_path = os.path.join(fishbot_description_path, 'urdf/fishbot.urdf')
    
    # 声明launch参数
    model_arg = DeclareLaunchArgument(
        name='model',
        default_value=fishbot_model_path,
        description='URDF模型文件路径'
    )
    
    # 获取robot_description参数
    robot_description = launch_ros.parameter_descriptions. ParameterValue(
        launch. substitutions.Command(
            ['cat ', LaunchConfiguration('model')]
        ),
        value_type=str
    )
    
    # robot_state_publisher节点
    robot_state_publisher_node = launch_ros.actions.Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description}]
    )
    
    # joint_state_publisher节点 
    # 节点只是启动了，但没有实际的关节状态数据源！
    joint_state_publisher_node = launch_ros.actions.Node(
        package='joint_state_publisher',
        executable='joint_state_publisher'
    )
    
    return launch.LaunchDescription([
        model_arg,
        robot_state_publisher_node,
        joint_state_publisher_node
    ])