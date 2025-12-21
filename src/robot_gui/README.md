终端1 ui
cd ~/Project/ros2_qt_ws
colcon build --packages-select robot_gui
source install/setup.bash
ros2 run robot_gui robot_gui


终端2  启动导航栈
cd ~/Project/ros2_ws
colcon build --packages-select fishbot_navigation2
source install/setup.bash
ros2 launch fishbot_navigation2 navigation2.launch.py

终端3 启动gazebo
cd ~/Project/ros2_ws
colcon build --packages-select fishbot_description
source install/setup.bash
ros2 launch fishbot_description gazebo_sim_launch.py

ros2 launch nav2_bringup bringup_launch.py
  

#### **Qt + ROS 跨线程通信  多线程项目** 

**项目架构**

核心：RosNode 线程 通过 订阅者的回调函数，触发信号Q_EMIT(data)，与qt界面主线程的槽函数 相连进行 UI界面刷新显示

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

![image-20251212192337140](/home/haney/.config/Typora/typora-user-images/image-20251212192337140.png)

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

**并没有涉及 锁**

所有回调都只是 **发出信号**，没有直接修改共享数据，参数都是值类型传递（std::vector会被复制，安全），**Qt的信号系统已经处理了线程同步**

```c++
// 伪代码：Qt发出跨线程信号时的内部操作

void emit_signal() {
    mutex_.lock();  // ← Qt自动加锁
    
    try {
        // 把信号事件放入接收者线程的事件队列
        event_queue. push(signal_event);
    } finally {
        mutex_.unlock();  // ← Qt自动解锁
    }
}

// 在接收者线程中处理
void process_events() {
    mutex_.lock();
    auto event = event_queue.pop();
    mutex_.unlock();
    
    // 现在在接收者线程中安全地执行槽函数
    slot_function(event. parameters);
}
```

