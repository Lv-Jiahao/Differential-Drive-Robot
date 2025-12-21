import launch
import launch_ros
from ament_index_python.packages import get_package_share_directory
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.actions import ExecuteProcess, TimerAction  # 添加导入
import subprocess
def generate_launch_description():

     # 【关键】在启动 launch 系统前清理
    try:
        subprocess.run("rm -f /tmp/tty_laser", shell=True, timeout=2)
        subprocess.run("pkill -9 -f tcp_server || true", shell=True, timeout=2)
        print("✓ Cleaned up old serial ports")
    except: 
        pass


    fishbot_bringup_dir = get_package_share_directory(
        'fishbot_bringup')
    # 这里修改了 ydlidar_ros2 包的package.xml文件
    ydlidar_ros2_dir = get_package_share_directory(
        'ydlidar')

        # 启动  将静态urdf -> tf   (base_footprint --> base_link --> laser_link ) ( 这里没涉及 动态)
    urdf2tf = launch.actions.IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [fishbot_bringup_dir, '/launch/', '/urdf2tf.launch.py']),
    )

    # 启动节点 将  odom --> base_footprint
    odom2tf = launch_ros.actions.Node(
        package='fishbot_bringup',
        executable='odom2tf',
        output='screen'
    )

      # 1.wifi模式 启动 DDS通信 micro-ROS（ESP32）和 ROS2（上位机）之间转换通信协议
    # microros_agent = launch_ros.actions.Node(
    #     package='micro_ros_agent',
    #     executable='micro_ros_agent',
    #     arguments=['udp4', '--port', '8888'],
    #     output='screen'
    # )

    # 2.串口模式
    # microros_agent = launch_ros.actions.Node(
    # package='micro_ros_agent',
    # executable='micro_ros_agent',
    # arguments=['serial', '--dev', '/dev/ttyUSB0', '-v6'],
    # output='screen'
    # )
    # 2.串口模式（添加波特率）
    microros_agent = launch_ros.actions.Node(
        package='micro_ros_agent',
        executable='micro_ros_agent',
        arguments=['serial', '--dev', '/dev/ttyUSB0', '-b', '115200', '-v6'],  # ← 添加这行
        output='screen'
    )

        # 启动 雷达板 wifi接收数据，转上位机 虚拟串口
    # ros_serial2wifi = launch_ros.actions.Node(
    #     package='ros_serial2wifi',
    #     executable='tcp_server',
    #     parameters=[{'serial_port': '/tmp/tty_laser',
    #                  'baudrate': 115200,
    #     'buffer_size': 4096,      # 增加缓冲区
    #     'timeout': 2.0,           # 增加超时时间
    #     'tcp_nodelay': True       }],# 禁用 Nagle 算法}
    #     output='screen'
    # )

    # ros_serial2wifi = launch_ros.actions.Node(
    #     package='ros_serial2wifi',
    #     executable='tcp_server',
    #     parameters=[{'serial_port': '/tmp/tty_laser',
    #                              'baudrate': 115200,
    #                             'buffer_size': 16384,      # ↑ 增加到 16KB（从 8192）
    #                             'timeout': 0.5,            # ↓ 减少超时（从 1.0 → 0.5）
    #                             'tcp_nodelay': True,       # 禁用 Nagle 算法
    #                             'read_timeout': 100        # 添加读取超时（毫秒）
                     
    #                  }],
    #     output='screen'
    # )

    # 启动雷达驱动
    ydlidar = launch.actions.IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [ydlidar_ros2_dir, '/launch/', '/ydlidar_launch.py']),
    )

    ydlidar_delayed = TimerAction(period=6.0, actions=[ydlidar])

  


    return launch.LaunchDescription([
        # cleanup_serial_port,  # ← 放在最开始！
        urdf2tf,
        odom2tf,
        microros_agent,
        # ros_serial2wifi,

        ydlidar_delayed,
      
    ])