#### 架构
ESP32 硬件层:
  编码器 → 脉冲计数 → getTicks()
           ↓
ESP32 软件层 (你自己写的):
  Kinematics 类 → 计算速度 → 计算位姿 → 里程计数据
           ↓
Micro-ROS:
  发布 /odom 话题 (nav_msgs/Odometry)
           ↓
ROS2 上位机:
  odom2tf 节点 → 订阅 /odom → 转换成 TF



┌─────────────┐
│   ESP32     │
├─────────────┤
│ 编码器+电机   │ ──串口──> micro_ros_agent ──> /odom ──> odom2tf ──> TF: odom → base_footprint
│ 激光雷达     │ ──WiFi──> tcp_server ──> /tmp/tty_laser ──> ydlidar_node ──> /scan
└─────────────┘

┌─────────────┐
│   ROS2 TF   │
├─────────────┤
│ map (amcl) │
│  └─ odom (odom2tf动态)
│      └─ base_footprint (odom2tf动态)
│          └─ base_link (URDF静态)
│              └─ laser_link (URDF静态)
└─────────────┘