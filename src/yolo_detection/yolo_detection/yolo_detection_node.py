#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String
from cv_bridge import CvBridge
import cv2
from ultralytics import YOLO
import json
from pathlib import Path

class YOLODetectionNode(Node):
    def __init__(self):
        super().__init__('yolo_detection_node')
        
        # 声明参数
        self.declare_parameter('model_name', 'yolov8s.pt')
        self.declare_parameter('confidence_threshold', 0.5)
        self.declare_parameter('device', 'cpu')
        # self.declare_parameter('device', 'cuda')
        self.declare_parameter('publish_image', True)
        
        # 获取参数
        model_name = self.get_parameter('model_name').get_parameter_value().string_value
        self.conf_threshold = self.get_parameter('confidence_threshold').get_parameter_value().double_value
        self.device = self.get_parameter('device').get_parameter_value().string_value
        self.publish_image = self.get_parameter('publish_image').get_parameter_value().bool_value
        
        # 查找模型文件
        model_path = self._find_model(model_name)
        self.get_logger().info(f'模型路径:  {model_path}')
        
        # 加载 YOLO 模型
        self.get_logger().info(f'加载模型..  .')
        try:
            self.model = YOLO(str(model_path))
            self.model.to(self.device)
            self.get_logger().info(f'模型加载成功！')
            self.get_logger().info(f'模型类别数: {len(self.model. names)}')
        except Exception as e:
            self.get_logger().error(f'模型加载失败: {e}')
            raise
        
        self.bridge = CvBridge()
        
        # 订阅图像
        self.image_subscriber = self.create_subscription(
            Image,
            '/camera/color/image_raw',
            self.image_callback,
            10
        )
        
        # 发布检测结果（JSON 格式）
        self.detections_publisher = self.create_publisher(
            String,
            '/yolo/detections',
            10
        )
        
        # 发布可视化图像
        if self.publish_image:
            self.image_publisher = self. create_publisher(
                Image,
                '/yolo/detections_image',
                10
            )
        
        self.frame_count = 0
        self.get_logger().info('✓ YOLO Detection Node 初始化完成')
    
    def _find_model(self, model_name:  str) -> Path:
        """查找模型文件"""
        candidates = [
            Path(__file__).parent.parent / 'models' / model_name,
            Path(__file__).parent / model_name,
            Path. home() / '.yolo_models' / model_name,
        ]
        
        self.get_logger().info(f'寻找模型:   {model_name}')
        
        for candidate in candidates:
            if isinstance(candidate, Path) and candidate.exists():
                self.get_logger().info(f'✓ 找到模型:  {candidate}')
                return candidate
        
        return Path(model_name)
    
    def image_callback(self, msg: Image):
        try:
            # 转换 ROS 图像到 OpenCV
            cv_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
            
            # YOLO 推理
            results = self.model(cv_image, conf=self.conf_threshold, verbose=False)
            
            # 可视化图像
            annotated_image = cv_image.copy()
            detections = []
            
            self.frame_count += 1
            
            # =============== 打印帧信息 ===============
            self. get_logger().info(f'\n{"="*60}')
            self.get_logger().info(f'处理第 {self. frame_count} 帧')
            self.get_logger().info(f'{"="*60}')
            
            for result in results:
                if result. boxes is not None:
                    num_detections = len(result. boxes)
                    self.get_logger().info(f'检测到 {num_detections} 个目标')
                    self.get_logger().info(f'{"-"*60}')
                    
                    for idx, box in enumerate(result.boxes, 1):
                        # 获取坐标
                        x1, y1, x2, y2 = box. xyxy[0].cpu().numpy()
                        x1, y1, x2, y2 = int(x1), int(y1), int(x2), int(y2)
                        
                        # 获取类别和置信度
                        class_id = int(box. cls[0])
                        confidence = float(box.conf[0])
                        class_name = self.model.names[class_id]
                        
                        center_x = (x1 + x2) // 2
                        center_y = (y1 + y2) // 2
                        width = x2 - x1
                        height = y2 - y1
                        
                        # ============ 详细打印检测结果 ============
                        self.get_logger().info(f'  目标{idx}:[{class_name} (ID: {class_id}), {confidence:.4f}, [({x1},{y1}) : ({x2},{y2})]]')
                        # self.get_logger().info(f'    {class_name} (ID: {class_id})')
                        # self.get_logger().info(f'    📊 置信度: {confidence:.4f} ({confidence*100:.2f}%)')
                        # self.get_logger().info(f'    📍 左上角坐标: ({x1}, {y1})')
                        # self.get_logger().info(f'    📍 右下角坐标: ({x2}, {y2})')
                        # self.get_logger().info(f'    📍 中心坐标: ({center_x}, {center_y})')
                        # self.get_logger().info(f'    📏 尺寸: 宽度={width}px, 高度={height}px')
                        # self.get_logger().info(f'    📦 边界框面积: {width*height}px²')
                        self.get_logger().info(f'{"-"*60}')
                        
                        # 保存检测结果
                        detections.append({
                            'class_id': class_id,
                            'class_name': class_name,
                            'confidence': round(confidence, 4),
                            'x1':  x1, 'y1':  y1,
                            'x2': x2, 'y2': y2,
                            'width': width,
                            'height': height,
                            'center_x': center_x,
                            'center_y': center_y,
                            'area': width * height,
                        })
                        
                        # 绘制边界框
                        cv2.rectangle(annotated_image, (x1, y1), (x2, y2), (0, 255, 0), 2)
                        cv2.putText(
                            annotated_image,
                            f'{class_name}:  {confidence:.3f}',
                            (x1, y1 - 10),
                            cv2.FONT_HERSHEY_SIMPLEX,
                            0.6,
                            (0, 255, 0),
                            2
                        )
                        # 绘制中心点
                        cv2.circle(annotated_image, (center_x, center_y), 4, (255, 0, 0), -1)
            
            # ============ 总结统计 ============
            if len(detections) > 0:
                self.get_logger().info(f'✅ 总计检测到 {len(detections)} 个目标')
                
                # 按类别统计
                class_counts = {}
                for det in detections:
                    class_name = det['class_name']
                    class_counts[class_name] = class_counts.get(class_name, 0) + 1
                
                self.get_logger().info(f'📈 类别统计:')
                for class_name, count in sorted(class_counts.items()):
                    self.get_logger().info(f'    {class_name}: {count} 个')
            else:
                self.get_logger().info(f'❌ 未检测到任何目标')
            
            self.get_logger().info(f'{"="*60}\n')
            
            # 发布检测结果（JSON 格式）
            detection_msg = String()
            detection_msg.data = json.dumps({
                'frame_id': self.frame_count,
                'timestamp': msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9,
                'num_detections':  len(detections),
                'detections': detections
            }, ensure_ascii=False)
            self.detections_publisher.publish(detection_msg)
            
            # 发布可视化图像
            if self.publish_image:
                annotated_msg = self.bridge.cv2_to_imgmsg(annotated_image, encoding='bgr8')
                annotated_msg.header = msg. header
                self.image_publisher.publish(annotated_msg)
        
        except Exception as e:  
            self.get_logger().error(f'❌ 处理图像出错: {e}')

def main(args=None):
    rclpy.init(args=args)
    node = YOLODetectionNode()
    rclpy.spin(node)
    rclpy.shutdown()

if __name__ == '__main__': 
    main()