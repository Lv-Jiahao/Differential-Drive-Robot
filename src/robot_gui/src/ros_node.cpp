#include "robot_gui/ros_node.hpp"
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/utils.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <chrono>
// 在文件开头添加
#include <QImage>

// todo yolo 在文件开头添加
#include <nlohmann/json.hpp>
#include <cv_bridge/cv_bridge.h>
#include <opencv2/imgproc.hpp>

using json = nlohmann::json;


RosNode::RosNode(int argc, char** argv) 
    : init_argc_(argc)
    , init_argv_(argv)
    , is_navigating_(false) {
}

RosNode::~RosNode() {
    if (rclcpp::ok()) {
        rclcpp::shutdown();
    }
    wait();
}

bool RosNode::init() {
    // 初始化 ROS2
    rclcpp::init(init_argc_, init_argv_);
    
    // 创建节点
    node_ = std::make_shared<rclcpp::Node>("robot_gui_node");
    
    Q_EMIT logMessage("ROS2 节点已创建");
    
    // 初始化 TF 监听
    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(node_->get_clock());
    tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);
    Q_EMIT logMessage("TF 监听已初始化");
    
    // todo 创建执行器
    executor_ = std::make_shared<rclcpp::executors::MultiThreadedExecutor>();
    
    // 创建发布者
    cmd_vel_pub_ = node_->create_publisher<geometry_msgs::msg::Twist>(
        "/cmd_vel", 10);
    Q_EMIT logMessage("已创建 /cmd_vel 发布者");
    
    goal_pose_pub_ = node_->create_publisher<geometry_msgs::msg::PoseStamped>(
        "/goal_pose", 10);
    Q_EMIT logMessage("已创建 /goal_pose 发布者");
    
    initial_pose_pub_ = node_->create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(
        "/initialpose", 10);
    Q_EMIT logMessage("已创建 /initialpose 发布者");
    
    // 创建订阅者 拿odom 里程计信息
    odom_sub_ = node_->create_subscription<nav_msgs::msg::Odometry>(
        "/odom", 10,
        std::bind(&RosNode::odomCallback, this, std::placeholders::_1));
    Q_EMIT logMessage("已创建 /odom 订阅者");

    map_sub_ = node_->create_subscription<nav_msgs::msg::OccupancyGrid>(
        "/map", rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable(),
        std::bind(&RosNode::mapCallback, this, std::placeholders::_1));
    Q_EMIT logMessage("已创建 /map 订阅者");

    scan_sub_ = node_->create_subscription<sensor_msgs::msg::LaserScan>(
        "/scan", 10,
        std::bind(&RosNode::scanCallback, this, std::placeholders::_1));
    Q_EMIT logMessage("已创建 /scan 订阅者");

    plan_sub_ = node_->create_subscription<nav_msgs::msg::Path>(
        "/plan", 10,
        std::bind(&RosNode::planCallback, this, std::placeholders::_1));
    Q_EMIT logMessage("已创建 /plan 订阅者");

	// todo 创建yolo 订阅者
	// 1.订阅 YOLO 检测结果（JSON）
	// yoloJson_sub_ = node_->create_subscription<std_msgs::msg::String>(
	// 	"/yolo/detections", 10, std::bind(&RosNode::yoloJson_Callback, this, std::placeholders::_1));
    // Q_EMIT logMessage("已创建 /yolo/detections 订阅者");
	// 2.订阅 YOLO 检测结果（图像）
	yoloImage_sub_ = node_->create_subscription<sensor_msgs::msg::Image>(
		"/yolo/detections_image", 10, std::bind(&RosNode::yoloImage_Callback, this, std::placeholders::_1));
    Q_EMIT logMessage("已创建 /yolo/detections_image 订阅者");


    // 创建 Navigation2 Action 客户端
    nav_action_client_ = rclcpp_action::create_client<NavigateToPose>(
        node_, "navigate_to_pose");
    Q_EMIT logMessage("已创建 navigate_to_pose 动作客户端");


    
    // todo 启动线程 （非虚，直接调用） --> 调用 纯虚函数 run() ---> 启动多线程
    start();
    
    Q_EMIT connected();
    Q_EMIT logMessage("ROS2 节点初始化成功!");
    Q_EMIT logMessage("正在等待 Navigation2 服务器...");
    
    return true;
}

void RosNode::shutdown() {
    Q_EMIT logMessage("关闭 ROS2 节点...");
    
    if (rclcpp::ok()) {
        rclcpp::shutdown();
    }
    
    Q_EMIT rosShutdown();
}
// todo 重写 Thread 线程 的 run 启动函数
void RosNode::run() {
    executor_->add_node(node_);
    executor_->spin();
    
    Q_EMIT disconnected();
}

void RosNode::setNavigationGoal(double x, double y, double theta) {
    if (!nav_action_client_) {
        Q_EMIT logMessage("导航客户端未初始化");
        return;
    }
    
    Q_EMIT logMessage("等待导航服务器...");
    
    // 增加等待时间至10秒
    if (!nav_action_client_->wait_for_action_server(std::chrono::seconds(10))) {
        Q_EMIT logMessage("错误: 导航服务器未响应 (超时10秒)");
        Q_EMIT logMessage("请检查 Navigation2 是否已启动: ros2 launch nav2_bringup navigation_launch.py");
        return;
    }
    
    Q_EMIT logMessage("导航服务器已连接，发送目标点");
    
    // 创建导航目标
    auto goal_msg = NavigateToPose::Goal();
    goal_msg.pose.header.stamp = node_->now();
    goal_msg.pose.header.frame_id = "map";
    goal_msg.pose.pose.position.x = x;
    goal_msg.pose.pose.position.y = y;
    goal_msg.pose.pose.position.z = 0.0;
    
    // 设置四元数方向
    tf2::Quaternion q;
    q.setRPY(0, 0, theta);
    goal_msg.pose.pose.orientation.x = q.x();
    goal_msg.pose.pose.orientation.y = q.y();
    goal_msg.pose.pose.orientation.z = q.z();
    goal_msg.pose.pose.orientation.w = q.w();
    
    Q_EMIT logMessage(QString("目标点: x=%.2f, y=%.2f, theta=%.2f°")
                     .arg(x, 0, 'f', 2)
                     .arg(y, 0, 'f', 2)
                     .arg(theta * 180.0 / M_PI, 0, 'f', 1));
    
    // 发送目标
    auto send_goal_options = rclcpp_action::Client<NavigateToPose>::SendGoalOptions();
    
    send_goal_options.goal_response_callback = 
        std::bind(&RosNode::goalResponseCallback, this, std::placeholders::_1);
    
    send_goal_options.feedback_callback = 
        std::bind(&RosNode::feedbackCallback, this, 
                  std::placeholders::_1, std::placeholders::_2);
    
    send_goal_options.result_callback = 
        std::bind(&RosNode::resultCallback, this, std::placeholders::_1);
    
    nav_action_client_->async_send_goal(goal_msg, send_goal_options);
    
    is_navigating_ = true;
    Q_EMIT logMessage(QString("已发送导航命令，等待机器人响应..."));
}

void RosNode::cancelNavigation() {
    if (is_navigating_ && nav_action_client_) {
        nav_action_client_->async_cancel_all_goals();
        is_navigating_ = false;
        stopRobot();
        Q_EMIT logMessage("导航已取消");
        Q_EMIT navigationFinished(false);
    }
}

void RosNode::setInitialPose(double x, double y, double theta) {
    auto msg = geometry_msgs::msg::PoseWithCovarianceStamped();
    msg.header.stamp = node_->now();
    msg.header.frame_id = "map";
    msg.pose.pose.position.x = x;
    msg.pose.pose.position.y = y;
    msg.pose.pose.position.z = 0.0;
    
    tf2::Quaternion q;
    q.setRPY(0, 0, theta);
    msg.pose.pose.orientation.x = q.x();
    msg.pose.pose.orientation.y = q.y();
    msg.pose.pose.orientation.z = q.z();
    msg.pose.pose.orientation.w = q.w();
    
    // 设置协方差
    msg.pose.covariance[0] = 0.25;  // x
    msg.pose.covariance[7] = 0.25;  // y
    msg.pose.covariance[35] = 0.06853892326654787;  // yaw
    
    initial_pose_pub_->publish(msg);
    
    Q_EMIT logMessage(QString("设置初始位置: (%1, %2, %3°)")
                     .arg(x, 0, 'f', 2)
                     .arg(y, 0, 'f', 2)
                     .arg(theta * 180.0 / M_PI, 0, 'f', 1));
}

void RosNode::publishVelocity(double linear, double angular) {
    auto msg = geometry_msgs::msg::Twist();
    msg.linear.x = linear;
    msg.angular.z = angular;
    cmd_vel_pub_->publish(msg);
}

void RosNode::stopRobot() {
    publishVelocity(0.0, 0.0);
}

// todo yoloJson 图像 回调函数
void RosNode::yoloJson_Callback(std_msgs::msg::String::SharedPtr msg) {
	try{
		// data: '{"frame_id": 52593, "timestamp": 1765518071.9045563, "num_detections": 3, "detections": [{"class_id": 66, "class_name": "keyboar...'
		auto json_data = json::parse(msg->data);
		QString html = QString::fromStdString("<b> YOLO 检测结果: </b><br><br>");
		int num_detections = json_data["num_detections"];
		html += QString("检测到 <b>%1</b>目标").arg(num_detections);  // %1是参数的位置

		if (num_detections > 0) {
			html += "<table style='width: 100%; border-collapse: collapse;'>";
			html += "<tr style='background-color: #ddd;'>"
                            "<th style='border: 1px solid #999; padding: 5px;'>类别</th>"
                            "<th style='border: 1px solid #999; padding: 5px;'>置信度</th>"
                            "<th style='border: 1px solid #999; padding: 5px;'>坐标</th>"
                            "</tr>";

		for(const auto &det: json_data["detections"]) {
            // 将 std::string 转换为 QString
			QString class_name = QString::fromStdString(det["class_name"]);
			float confidence = det["confidence"];
			int x1 = det["x1"];
			int y1 = det["y1"];
			int x2 = det["x2"];
			int y2 = det["y2"];
			int center_x = det["center_x"], center_y = det["center_y"];

                        html += "<tr style='border-bottom: 1px solid #ddd;'>";
                        html += QString(
                            "<td style='border: 1px solid #999999ff; padding: 5px;'><b>%1</b></td>"
                            "<td style='border: 1px solid #999; padding: 5px;'>%2%</td>"
                            "<td style='border: 1px solid #999; padding: 5px;'>"
                            "[(%3,%4):(%5,%6)]<br><i>中心: (%7,%8)</i></td>"
                        ).arg(class_name)
                         .arg(confidence * 100, 0, 'f', 2)
                         .arg(x1).arg(y1).arg(x2).arg(y2)
                         .arg(center_x).arg(center_y);
                        html += "</tr>";
            }
                    html += "</table>";
        }
        // yoloJson_label_->setText(html);
		Q_EMIT yoloJsonReceived(html);
	}catch (const std::exception &e) {
                // detection_label_->setText(
                    //QString(" 解析检测结果失败: %1").arg(e.what())
                	Q_EMIT logMessage(QString("解析YOLO检测结果失败: %1").arg(e.what()));
					// );
    }
}
// todo yoloImage 图像 回调函数
void RosNode::yoloImage_Callback(sensor_msgs::msg::Image::SharedPtr msg) {
    RCLCPP_INFO(node_->get_logger(), "[1] 进入图像回调");
    
    try {
        if (!msg || msg->data.empty()) {
            RCLCPP_WARN(node_->get_logger(), "图像消息为空");
            return;
        }
        RCLCPP_INFO(node_->get_logger(), "[2] 消息有效");
        
        cv_bridge::CvImagePtr cv_ptr;
        try {
            cv_ptr = cv_bridge::toCvCopy(msg, sensor_msgs::image_encodings::BGR8);
            RCLCPP_INFO(node_->get_logger(), "[3] cv_bridge 转换成功");
        } catch (cv_bridge::Exception& e) {
            RCLCPP_ERROR(node_->get_logger(), "cv_bridge 异常: %s", e.what());
            return;
        }
        
        cv::Mat rgb_image;
        cv::cvtColor(cv_ptr->image, rgb_image, cv::COLOR_BGR2RGB);
        RCLCPP_INFO(node_->get_logger(), "[4] 颜色转换成功");
        
        QImage qimage(rgb_image.data,
                     rgb_image.cols,
                     rgb_image.rows,
                     rgb_image.step,
                     QImage::Format_RGB888);
        RCLCPP_INFO(node_->get_logger(), "[5] QImage 创建成功");
        
        QImage qimage_copy = qimage.copy();
        RCLCPP_INFO(node_->get_logger(), "[6] QImage 深拷贝成功");
        
        Q_EMIT yoloImageReceived(qimage_copy);
        RCLCPP_INFO(node_->get_logger(), "[7] 信号发送成功");
        
    } catch(const std::exception &e) {
        RCLCPP_ERROR(node_->get_logger(), "❌ 处理YOLO图像失败: %s", e.what());
    }
}

// void RosNode::yoloImage_Callback(sensor_msgs::msg::Image::SharedPtr msg) {
//     try {
//         // 检查消息有效性
//         if (!msg || msg->data.empty()) {
//             Q_EMIT logMessage("接收到空的图像消息");
//             return;
//         }
        
//         // 检查图像尺寸
//         if (msg->width == 0 || msg->height == 0) {
//             Q_EMIT logMessage("图像尺寸无效");
//             return;
//         }
        
//         // 使用 toCvCopy 创建独立副本
//         cv_bridge::CvImagePtr cv_ptr;
//         try {
//             cv_ptr = cv_bridge::toCvCopy(msg, sensor_msgs::image_encodings::BGR8);
//         } catch (cv_bridge::Exception& e) {
//             Q_EMIT logMessage(QString("cv_bridge 异常: %1").arg(e.what()));
//             return;
//         }
        
//         // BGR -> RGB
//         cv::Mat rgb_image;
//         cv::cvtColor(cv_ptr->image, rgb_image, cv::COLOR_BGR2RGB);
        
//         // 创建 QImage 并立即深拷贝
//         QImage qimage(rgb_image.data,
//                      rgb_image.cols,
//                      rgb_image.rows,
//                      rgb_image.step,
//                      QImage::Format_RGB888);
        
//         QImage qimage_copy = qimage.copy();
        
//         // 发送信号
//         Q_EMIT yoloImageReceived(qimage_copy);
        
//     } catch(const std::exception &e) {
//         Q_EMIT logMessage(QString("处理YOLO图像失败: %1").arg(e.what()));
//     }
// }

// void RosNode::yoloImage_Callback(sensor_msgs::msg::Image::SharedPtr msg) {
//     try{
//         // 接收 ROS 图像消息(OpenCV) msg（sensor_msgs::msg::Image 类型）,转换为 OpenCV 格式 使用 cv_bridge,存储到 cv::Mat 变量 cv_image 中，格式为 BGR 8位
//         // 1. ROS -> OpenCV
// 		cv::Mat cv_image = cv_bridge::toCvShare(msg,"bgr8")->image;

//         // 将图像从 BGR 格式 转换为 RGB 格式，qt期望的是 rgb  : BGR -> RGB
//         cv::Mat rgb_image;
//         cv::cvtColor(cv_image, rgb_image, cv::COLOR_BGR2RGB);
//         // 创建一个 QImage 对象  OpenCV -> Qt
//         QImage qimage(rgb_image.data,
//                     rgb_image.cols,
//                     rgb_image.rows,
//                     rgb_image.step,
//                     QImage::Format_RGB888);
        
//         // QImage 转 QPixmap  自动缩放
//         // QPixmap pixmap = QPixmap::fromImage(q_image);
//         // yoloImage_label_->setPixmap(   // 显示图像
//         //            pixmap.scaledToWidth(
//         //                yoloImage_label_->width(),
//         //                Qt::SmoothTransformation
//         //            )
//         //        );
// 		// 更新UI
// 		Q_EMIT yoloImageReceived(qimage);
//         }catch(const std::exception &e){
//             //qWarning() << "Failed to display image:" << e.what();
//         	Q_EMIT logMessage(QString("处理YOLO图像失败: %1").arg(e.what()));
// 		}
// }



// 回调函数实现
void RosNode::odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg) {
    // 从 odom 获取方向（方向在 odom 和 map 中是一样的）
    tf2::Quaternion q(
        msg->pose.pose.orientation.x,
        msg->pose.pose.orientation.y,
        msg->pose.pose.orientation.z,
        msg->pose.pose.orientation.w);
    
    current_orientation_ = tf2::getYaw(q);
    
    // 尝试从 TF 获取 map 坐标系中的位置
    if (tf_buffer_) {
        try {
            // 查询 map -> base_link 的变换
            geometry_msgs::msg::TransformStamped transform_stamped = 
                tf_buffer_->lookupTransform("map", "base_link", rclcpp::Time(0));
            
            current_position_.setX(transform_stamped.transform.translation.x);
            current_position_.setY(transform_stamped.transform.translation.y);
            
        } catch (tf2::TransformException &ex) {
            // 如果 TF 查询失败，使用 odom 中的位置
            current_position_.setX(msg->pose.pose.position.x);
            current_position_.setY(msg->pose.pose.position.y);
        }
    } else {
        // TF 未初始化，使用 odom 位置
        current_position_.setX(msg->pose.pose.position.x);
        current_position_.setY(msg->pose.pose.position.y);
    }
    // 计算完毕后 将数据
    Q_EMIT positionUpdated(current_position_.x(), 
                           current_position_.y(), 
                           current_orientation_);
}

// todo map的回调函数
void RosNode::mapCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg) {
    std::vector<int8_t> map_data(msg->data.begin(), msg->data.end());
    
    // 获取地图的原点（左下角位置）
    double origin_x = msg->info.origin.position.x;
    double origin_y = msg->info.origin.position.y;

	for (int i = 0; i < msg->data.size(); i++) {
	}

    Q_EMIT mapReceived(msg->info.width, 
                       msg->info.height, 
                       msg->info.resolution, 
                       map_data,
                       origin_x,
                       origin_y);
    
    Q_EMIT logMessage(QString("接收到地图: %1x%2, 分辨率: %3, 原点: (%4, %5)")
                     .arg(msg->info.width)
                     .arg(msg->info.height)
                     .arg(msg->info.resolution)
                     .arg(origin_x, 0, 'f', 3)
                     .arg(origin_y, 0, 'f', 3));
}

void RosNode::scanCallback(const sensor_msgs::msg::LaserScan::SharedPtr msg) {
    std::vector<float> ranges(msg->ranges.begin(), msg->ranges.end());
    
    Q_EMIT laserScanReceived(ranges, 
                            msg->angle_min, 
                            msg->angle_max);
}

void RosNode::planCallback(const nav_msgs::msg::Path::SharedPtr msg) {
    std::vector<QPointF> path;
    
    for (const auto& pose : msg->poses) {
        path.push_back(QPointF(pose.pose.position.x, 
                               pose.pose.position.y));
    }
    
    Q_EMIT pathReceived(path);
}

// Navigation Action 回调
void RosNode::goalResponseCallback(std::shared_future<GoalHandleNav::SharedPtr> future) {
    auto goal_handle = future.get();
    if (!goal_handle) {
        Q_EMIT logMessage("目标被拒绝");
        is_navigating_ = false;
    } else {
        Q_EMIT logMessage("目标已接受，开始导航");
        Q_EMIT navigationStarted();
    }
}

void RosNode::feedbackCallback(GoalHandleNav::SharedPtr,
    const std::shared_ptr<const NavigateToPose::Feedback> feedback) {
    
    double current_x = feedback->current_pose.pose.position.x;
    double current_y = feedback->current_pose.pose.position.y;
    double remaining = feedback->distance_remaining;
    
    Q_EMIT navigationFeedback(current_x, current_y, remaining);
}

void RosNode::resultCallback(const GoalHandleNav::WrappedResult& result) {
    is_navigating_ = false;
    
    switch (result.code) {
        case rclcpp_action::ResultCode::SUCCEEDED:
            Q_EMIT logMessage("导航成功完成");
            Q_EMIT navigationFinished(true);
            break;
        case rclcpp_action::ResultCode::ABORTED:
            Q_EMIT logMessage("导航被中止");
            Q_EMIT navigationFinished(false);
            break;
        case rclcpp_action::ResultCode::CANCELED:
            Q_EMIT logMessage("导航被取消");
            Q_EMIT navigationFinished(false);
            break;
        default:
            Q_EMIT logMessage("导航结束：未知状态");
            Q_EMIT navigationFinished(false);
            break;
    }
}

std::vector<QPointF> RosNode::transformLaserScanToMap(
    const std::vector<float>& ranges,
    float angle_min, float angle_max) {
    
    std::vector<QPointF> transformed_points;
    
    if (!tf_buffer_ || ranges.empty()) {
        return transformed_points;
    }
    
    try {
        // 查询 map -> laser_link 的变换
        geometry_msgs::msg::TransformStamped transform_stamped = 
            tf_buffer_->lookupTransform("map", "laser_link", rclcpp::Time(0));
        
        // 提取位置和方向
        double laser_x = transform_stamped.transform.translation.x;
        double laser_y = transform_stamped.transform.translation.y;
        
        tf2::Quaternion q(
            transform_stamped.transform.rotation.x,
            transform_stamped.transform.rotation.y,
            transform_stamped.transform.rotation.z,
            transform_stamped.transform.rotation.w);
        
        double laser_yaw = tf2::getYaw(q);
        
        // 计算每个激光点
        float angle_step = 0.0f;
        if (ranges.size() > 1) {
            angle_step = (angle_max - angle_min) / (float)(ranges.size() - 1);
        }
        
        for (size_t i = 0; i < ranges.size(); ++i) {
            float range = ranges[i];
            
            // 检查有效范围
            if (std::isfinite(range) && range > 0.05 && range < 50.0) {
                float scan_angle = angle_min + i * angle_step;
                
                // 激光点在 laser_link 坐标系中的位置
                double laser_point_x = range * std::cos(scan_angle);
                double laser_point_y = range * std::sin(scan_angle);
                
                // 旋转到 map 坐标系
                double map_x = laser_x + laser_point_x * std::cos(laser_yaw) 
                                       - laser_point_y * std::sin(laser_yaw);
                double map_y = laser_y + laser_point_x * std::sin(laser_yaw) 
                                       + laser_point_y * std::cos(laser_yaw);
                
                transformed_points.push_back(QPointF(map_x, map_y));
            }
        }
        
    } catch (tf2::TransformException &ex) {
        // TF 查询失败，返回空列表
        return transformed_points;
    }
    
    return transformed_points;
}