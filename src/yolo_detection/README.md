##### 安装依赖
**Python YOLO 库**

```
pip install ultralytics opencv-python
```

**ROS2 依赖**

```
sudo apt install ros-foxy-vision-msgs ros-foxy-cv-bridge
```

###### 启动 RealSense D435 相机
```shell
# 终端1
ros2 launch realsense2_camera rs_launch.py
# 终端2
cd ~/Project/ros2_qt_ws
colcon build --packages-select yolo_detection --symlink-install
source install/setup.bash
ros2 run yolo_detection yolo_detection_node
```

##### yolov8模型
实例分割模型（Instance Segmentation）
yolov8n-seg.pt  (3.4 MB)
yolov8s-seg.pt  (27.1 MB)
yolov8m-seg.pt  (49.7 MB)
yolov8l-seg.pt  (94.9 MB)
yolov8x-seg.pt  (258.8 MB)

姿态估计模型（Pose Estimation） 人体关键点检测（17个关键点）
yolov8n-pose.pt       (6.6 MB)
yolov8s-pose.pt       (29.4 MB)
yolov8m-pose.pt       (53 MB)
yolov8l-pose.pt       (99 MB)
yolov8x-pose.pt       (275 MB)
yolov8x-pose-p6.pt    (370 MB)  # 高分辨率版本

定向边界框模型 用于旋转物体检测（遥感、航拍）
yolov8n-obb. pt  (3.3 MB)
yolov8s-obb.pt  (27.5 MB)
yolov8m-obb. pt  (50.5 MB)
yolov8l-obb.pt  (97 MB)
yolov8x-obb.pt  (274 MB)

分类模型（Classification） 用于图像分类而非检测：
yolov8n-cls.pt  (4.3 MB)
yolov8s-cls.pt  (22.5 MB)
yolov8m-cls.pt  (49.7 MB)
yolov8l-cls.pt  (99.7 MB)
yolov8x-cls.pt  (258.2 MB)

wget https://github.com/ultralytics/assets/releases/download/v0.0.0/yolov8s.pt