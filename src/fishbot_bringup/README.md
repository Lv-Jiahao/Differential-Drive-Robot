###### fishbot_bringup功能包

此功能包 主要 把 **fishbot_description** 功能包的 urdf 机器人描述文件转化成静态 tf 发布

```shell
cd ~/Project/Micro-ros
colcon build
source install/setup.bash
ros2 launch fishbot_bringup urdf2tf.launch.py

# rqt查看
```

rqt TF tree

<img src="/home/haney/.config/Typora/typora-user-images/image-20251210224158652.png" alt="image-20251210224158652" style="zoom:67%;" />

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

![alt text](image.png)

而在底层mirco ros里 定义了odom 话题的格式

```c++
# example_motion_control/src/main.cpp
.........
    // 初始化msg  在odom消息 里 该消息为 string 类型
    msg_odom.header.frame_id = micro_ros_string_utilities_set(msg_odom.header.frame_id, "odom");
    msg_odom.child_frame_id = micro_ros_string_utilities_set(msg_odom.child_frame_id, "base_footprint");
    ......
```

同时启动这两者

![image-20251211130510514](/home/haney/.config/Typora/typora-user-images/image-20251211130510514.png)