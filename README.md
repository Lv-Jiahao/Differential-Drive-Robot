### 基于ros2的智能巡检机器人系统

该项目构建了以Nuc11为上位机、esp32为下位机的异构硬件平台，通过集成Realsense D435 深度相机和激光雷达，结合YOLOv8视觉算法与qt5交互界面，实现了机器人环境感知与实时目标检测功能。

<img src="./docs/images/image-20251221163654269.png" alt="image-20251221163654269" style="zoom: 33%;" />

<img src="./docs/images/image-20251221163821689.png" alt="image-20251221163821689" style="zoom:50%;" />

**项目一键启动：**

```shell
# 一键启动上下位机(串口)、雷达与上位机(wifi/tcp)、启动雷达驱动、urdf->静态tf变换
cd ~/Project/Micro-ros
colcon build
source install/setup.bash
ros2 launch fishbot_bringup bringup.launch.py

# 启动导航
cd ~/Project/Micro-ros
colcon build
source install/setup.bash
ros2 launch fishbot_navigation2 navigation2.launch.py use_sim_time:=false

 
# 一键启动D435相机、yolo、qt界面ui88   z
cd ~/Project/Micro-ros
colcon build
source install/setup.bash
ros2 launch fishbot_bringup  yolo2qt.py

# 键盘测试
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/cmd_vel

# 建图 启动slamtoolbox
ros2 launch slam_toolbox online_async_launch.py use_sim_time:=false
ros2 launch slam_toolbox online_sync_launch.py use_sim_time:=False

# 保存地图
ros2 run nav2_map_server map_saver_cli -f map
```

**项目 qt 控制面板**：

<img src="./docs/images/image-20251215132053636.png" alt="image-20251221163821689" style="zoom:50%;" />

**项目结构：**

```
┌─────────────┐
│   ESP32     │
├─────────────┤
│ 编码器+电机   │ ──串口──> micro_ros_agent ──> /odom ──> odom2tf ──> TF: odom → base_footprint
│ 激光雷达     │ ──WiFi──> tcp_server ──> /tmp/tty_laser ──> ydlidar_node ──> /scan
└─────────────┘





│   ROS2 TF   │
├─────────────┤
│ map (amcl) │
│  └─ odom (odom2tf动态)
│      └─ base_footprint (odom2tf动态)
│          └─ base_link (URDF静态)
│              └─ laser_link (URDF静态)
└─────────────┘
```



### example_motion_control (差分机器人运动控制)

##### 1.模块介绍

基于 ESP32 的差分驱动机器人控制系统，实现 PID 速度控制和运动学解算。

- 微控制器：ESP32 Dev Module
- 开发工具：PlatformIO
- 语言：C++11
- 框架：Arduino (Espressif32)

##### 2.模块核心

###### 1.PID速度控制 (PidController)

离散 PID 控制器，独立控制左右两个轮子的速度。

**PID 公式**：

```
​```math
output = K_p \cdot e + K_i \cdot \sum e + K_d \cdot \Delta e
​```
```


$$
output = K_p \cdot e + K_i \cdot \sum e + K_d \cdot \Delta e
$$

- 积分饱和保护（防止积分溢出）
- 输出限制范围

**PidController类接口**

```C++
float update(float current);           // 输入反馈值，返回控制量
void update_target(float target);      // 设置目标值
void update_pid(float kp, float ki, float kd);  // 配置PID参数
void out_limit(float min, float max);  // 设置输出限制
void reset();                          // 重置控制器
```

###### 2. 运动学模型 (Kinematics)

**正运动学**（电机速度 → 机器人速度）：

```
​```math
v_J = v - \frac{\omega \cdot l}{2}
​```

​```math
\omega = \frac{v_r - v_l}{l}
​```
```


$$
v = \frac{v_l + v_r}{2} 
$$
$$
\omega = \frac{v_r - v_l}{l}
$$

**逆运动学**（目标速度 → 电机速度）：

```
​```math
v_l = v - \frac{l \cdot \omega}{2}
​```
​```math
v_r = v + \frac{l \cdot \omega}{2}
​```
```


$$
v_l = v - \frac{l \cdot \omega}{2}\\
v_r = v + \frac{l \cdot \omega}{2}
$$
其中 $l$ 为左右轮间距

**里程计更新**：

```
​```math
\theta(t) = \theta(t-1) + \omega \cdot \Delta t
​```
​```math
x(t) = x(t-1) + v \cdot \cos(\theta) \cdot \Delta t
​```
​```math
y(t) = y(t-1) + v \cdot \sin(\theta) \cdot \Delta t
​```
```


$$
\theta(t) = \theta(t-1) + \omega \cdot \Delta t\\
x(t) = x(t-1) + v \cdot \cos(\theta) \cdot \Delta t\\
y(t) = y(t-1) + v \cdot \sin(\theta) \cdot \Delta t
$$
**Kinematics类接口**

```C++
void Kinematics_forward(float vl, float vr, float* v, float* w);   // 正解
void Kinematics_inverse(float v, float w, float* vl, float* vr);   // 逆解
void update_motor_speed(uint64_t t, int32_t ticks_l, int32_t ticks_r);  // 更新速度
odom_param_t& get_odom();              // 获取里程计数据
void set_whell_distance(float l);      // 设置轮间距
void set_motor_param(uint8_t id, float mm_per_pulse);  // 设置脉冲距离
```

###### 3. 硬件驱动

**电机驱动** - `Esp32McpwmMotor`

- 两个直流电机 PWM 控制
- 支持正转、反转、停止

**编码器反馈** - `Esp32PcntEncoder`

- 硬件脉冲计数器

- 读取编码盘转速

  | 库名               | 功能               |
  | ------------------ | ------------------ |
  | `Esp32McpwmMotor`  | 直流电机 PWM 控制  |
  | `Esp32PcntEncoder` | 硬件脉冲计数       |
  | `Arduino.h`        | ESP32 Arduino 框架 |

  

### 功能包

#### 1.fishbot_bringup

此功能包 主要 把 **fishbot_description** 功能包的 urdf 机器人描述文件转化成静态 tf 发布

```shell
# 启动
cd ~/Project/Micro-ros
colcon build
source install/setup.bash
ros2 launch fishbot_bringup urdf2tf.launch.py

# rqt 查看 TF tree
rqt
```

![image-20251210224158652](./docs/images/image-20251210224158652.png)

**odom2tf .cpp 节点**

将接收到的里程计消息（Odometry）转换为TF变换信息

```shell
haney@Jiahao-MS-7D90:~$ ros2 topic echo /odom

header:
  stamp:
    sec: 1765428760
    nanosec: 73000000
  frame_id: odom
child_frame_id: base_footprint
```

![image](./docs/images/image.png)

而在底层mirco ros里 定义了odom 话题的格式

```shell
# example_motion_control/src/main.cpp
.........
    // 初始化msg  在odom消息 里 该消息为 string 类型
    msg_odom.header.frame_id = micro_ros_string_utilities_set(msg_odom.header.frame_id, "odom");
    msg_odom.child_frame_id = micro_ros_string_utilities_set(msg_odom.child_frame_id, "base_footprint");
    ......
```

**完整的TF tree**

![image-20251211130510514](./docs/images/image-20251211130510514.png)

#### **2.fishbot_description**

描述机器人模型的物理属性、几何结构、运动学等特性

#### robot_gui

###### **Qt + ROS 跨线程通信  多线程模块**

**核心**：RosNode 线程 通过 订阅者的回调函数，触发信号Q_EMIT(data)，与qt界面主线程的槽函数 相连进行 UI界面刷新显示

```c++
进程（robot_gui_node）
│
├─ 主线程（Qt事件循环）
│  ├─ QApplication::exec()
│  ├─ MainWindow 窗口
│  ├─ 所有UI控件
│  └─ 接收用户输入
│
└─ ROS2线程（RosNode继承自QThread）
   ├─ rclcpp:: spin()（ROS2事件循环）
   ├─ 订阅ROS话题
   ├─ 发布ROS命令
   └─ 处理回调函数
    
    
┌─────────────────┐      ROS消息       ┌─────────────────────┐
│                 │  ───────────────> │                     │
│   ROS网络/节点   │                    │   ROS订阅者回调      │
│                 │                    │   （ROS线程）        │
└─────────────────┘                    └──────────┬──────────┘
                                                  │
                                                  │ Q_EMIT newData(data)
                                                  ▼
┌─────────────────┐     信号槽连接     ┌─────────────────────┐
│                 │  ←─────────────── │                     │
│  Qt GUI主线程   │                    │   QObject信号发射    │
│                 │                    │   （仍在线程）       │
└─────────────────┘                    └─────────────────────┘
      │
      │ 槽函数执行
      ▼
┌─────────────────┐
│                 │
│   UI界面更新     │
│   （线程安全）    │
└─────────────────┘
    
    
    
 * 线程模型：
 *   主线程（Qt事件循环）
 *     ↓ (信号槽)
 *   RosNode线程（ROS2事件循环）
 *     ↓ (订阅回调)
 *   信号发射 → 主线程槽函数
```

**多线程池**

![image-20251212192337140](./docs/images/image-20251212192337140.png)

```C++
// ros_node.cpp  创建多个工作线程（默认 = CPU核心数） 
executor_ = std::make_shared<rclcpp::executors::MultiThreadedExecutor>();

主线程
└─ onForwardPressed()
   └─ ros_node_->publishVelocity(0.5, 0)  (在主线程调用)

ROS2系统
├─ 工作线程1：处理 /odom 回调
├─ 工作线程2：处理 /map 回调
├─ 工作线程3：处理 /scan 回调
└─ 工作线程4：处理 /plan 回调

所有信号汇聚：
├─ 工作线程1 Q_EMIT positionUpdated()
├─ 工作线程2 Q_EMIT mapReceived()
├─ 工作线程3 Q_EMIT laserScanReceived()
└─ 工作线程4 Q_EMIT pathReceived()
   │
   │ (Qt信号系统自动转发)
   │
   主线程
   ├─ onPositionUpdated() → updateRobotPose()
   ├─ onMapReceived() → updateMap()
   ├─ onLaserReceived() → updateLaserScan()
   └─ onPathReceived() → updatePath()
```

#### ydlidar_ros2 

此包为雷达驱动包，主要将雷达扫描的信号传输到主控板，然后通过wifi传输。

```shell
# 查看虚拟端口
ls -la /tmp/tty_laser
# 读取原生雷达数据
cat /tmp/tty_laser  # Try reading from the port
```

此时需要配置该功能包下的 **\params\ydlidar.yaml**

```python
ydlidar_node:
  ros__parameters:
    port: /tmp/tty_laser # 激光雷达端口
    frame_id: laser_link # 坐标系ID
    ....
```

#### ros_serial2wifi

此包也主要将雷达信号解析成**/scan** 话题主要定义wifi --> 串口的解包，雷达板与主机间是wifi/tcp通信，wifi数据信号传输到上位机后，仍需要定义一个虚拟串口，进行数据解包。**bringup.launch.py**

```python
    ros_serial2wifi = launch_ros.actions.Node(
        package='ros_serial2wifi',
        executable='tcp_server',
        parameters=[{'serial_port': '/tmp/tty_laser',
                                 'baudrate': 115200,
                                'buffer_size': 16384,      # ↑ 增加到 16KB（从 8192）
                                'timeout': 0.5,            # ↓ 减少超时（从 1.0 → 0.5）
                                'tcp_nodelay': True,       # 禁用 Nagle 算法
                                'read_timeout': 100        # 添加读取超时（毫秒）
                     
                     }],
        output='screen'
    )
```

