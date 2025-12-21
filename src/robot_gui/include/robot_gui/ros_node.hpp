/**
 * @file ros_node.hpp
 * @brief ROS2节点管理类
 * 
 * RosNode 是整个应用与ROS2系统的通信中枢。它负责：
 * - 初始化和管理ROS2节点
 * - 与Navigation2系统通信（发送导航目标、接收反馈）
 * - 订阅各种传感器数据（里程计、地图、激光雷达）
 * - 发布速度指令
 * - 管理坐标系转换（TF2）
 * 
 * 这个类继承自QThread，在独立的线程中运行ROS2的事件循环，
 * 使用信号槽机制与Qt主线程通信，避免阻塞UI。
 */

#ifndef ROS_NODE_HPP
#define ROS_NODE_HPP

#include <QThread>
#include <QObject>
#include <QString>
#include <QPointF>
#include <vector>
#include <memory>

// ========== ROS2 相关头文件 ==========
#include <rclcpp/rclcpp.hpp>                              // ROS2核心库
#include <geometry_msgs/msg/twist.hpp>                    // 速度指令 (线性+角速度)
#include <geometry_msgs/msg/pose_stamped.hpp>             // 带时间戳的位姿
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>  // 带协方差的位姿（AMCL输出）
#include <nav_msgs/msg/odometry.hpp>                      // 里程计数据 (来自/odom话题)
#include <nav_msgs/msg/occupancy_grid.hpp>                // 占用网格地图 (来自/map话题)
#include <nav_msgs/msg/path.hpp>                          // 规划路径 (来自/plan话题)
#include <sensor_msgs/msg/laser_scan.hpp>                 // 激光扫描数据 (来自/scan话题)
#include <std_msgs/msg/string.hpp>                        // 标准字符串消息
#include <nav2_msgs/action/navigate_to_pose.hpp>          // Navigation2导航动作
#include <rclcpp_action/rclcpp_action.hpp>                // ROS2动作客户端
#include <tf2_ros/transform_listener.h>                   // TF2变换监听器
#include <tf2_ros/buffer.h>                               // TF2缓存
// todo
#include <sensor_msgs/msg/image.hpp>                      // 接收图片

/**
 * @class RosNode
 * @brief ROS2节点线程类
 * 
 * 作为Qt应用与ROS2系统的桥梁：
 * - 在后台线程运行ROS2事件循环
 * - 通过Qt信号槽与主UI线程通信
 * - 管理所有ROS2通信（发布、订阅、动作）
 * - 处理坐标系变换
 * 
 * 线程模型：
 *   主线程（Qt事件循环）
 *     ↓ (信号槽)
 *   RosNode线程（ROS2事件循环）
 *     ↓ (订阅回调)
 *   信号发射 → 主线程槽函数
 */
class RosNode : public QThread {  // ← 继承自线程类
    Q_OBJECT

public:
    /**
     * @brief 构造函数
     * @param argc ROS2命令行参数个数
     * @param argv ROS2命令行参数数组
     * 
     * @note 构造函数只是保存参数，实际初始化在init()中进行
     */
    RosNode(int argc, char** argv);
    
    /**
     * @brief 析构函数
     * 确保ROS2系统被正确关闭
     */
    virtual ~RosNode();
    
    /**
     * @brief 初始化ROS2系统
     * 
     * 执行步骤：
     * 1. 初始化ROS2
     * 2. 创建ROS2节点
     * 3. 创建TF2监听器（用于坐标系转换）
     * 4. 创建多线程执行器
     * 5. 创建发布者：/cmd_vel（速度指令）、/goal_pose、/initialpose
     * 6. 创建订阅者：/odom、/map、/scan、/plan
     * 7. 创建Navigation2 Action客户端（navigate_to_pose）
     * 8. 启动后台线程运行ROS2事件循环
     * 
     * @return true初始化成功，false失败
     */
    bool init();
    
    /**
     * @brief 关闭ROS2系统
     * 释放所有ROS2资源，停止后台线程
     */
    void shutdown();
    
    /**
     * @brief 发送导航目标给Navigation2
     * 
     * 工作流程：
     * 1. 等待Navigation2动作服务器可用
     * 2. 创建NavigateToPose目标消息
     * 3. 异步发送目标并注册回调函数
     * 4. 发出navigationStarted()信号
     * 
     * @param x 目标点X坐标（米，map坐标系）
     * @param y 目标点Y坐标（米，map坐标系）
     * @param theta 目标朝向角（弧度）
     */
    void setNavigationGoal(double x, double y, double theta);
    
    /**
     * @brief 取消当前导航任务
     * 向Navigation2发送取消命令，停止机器人运动
     */
    void cancelNavigation();
    
    /**
     * @brief 设置机器人初始位置
     * 
     * 发布/initialpose话题，用于AMCL定位系统进行初始化位置设置
     * 通常在启动导航前调用一次
     * 
     * @param x 初始位置X坐标（米，map坐标系）
     * @param y 初始位置Y坐标（米，map坐标系）
     * @param theta 初始朝向角（弧度）
     */
    void setInitialPose(double x, double y, double theta);
    
    /**
     * @brief 发布速度指令
     * 
     * 直接向/cmd_vel话题发布速度指令
     * 用于手动控制或低级运动控制
     * 
     * @param linear 线性速度（m/s），正向前，负向后
     * @param angular 角速度（rad/s），正向左，负向右
     */
    void publishVelocity(double linear, double angular);
    
    /**
     * @brief 停止机器人
     * 等价于 publishVelocity(0.0, 0.0)
     */
    void stopRobot();
    
    // ============ Getter方法 ============
    
    /**
     * @brief 查询当前是否正在导航
     * @return true正在导航，false导航未进行或已完成
     */
    bool isNavigating() const { return is_navigating_; }
    
    /**
     * @brief 获取当前机器人位置
     * @return QPointF(x, y) - map坐标系中的位置
     */
    QPointF getCurrentPosition() const { return current_position_; }
    
    /**
     * @brief 获取当前机器人朝向
     * @return 朝向角（弧度），范围[-π, π]
     */
    double getCurrentOrientation() const { return current_orientation_; }
    
    /**
     * @brief 将激光扫描数据转换到map坐标系
     * 
     * 使用TF2系统查询 map → laser_link 的变换，
     * 将激光原始数据（距离+角度）转换为map坐标系中的世界坐标
     * 
     * 变换过程：
     *   激光原始数据 (距离r, 角度θ)
     *     ↓
     *   激光本地坐标：(r*cos(θ), r*sin(θ))
     *     ↓ [TF查询]
     *   map坐标系：通过旋转和平移变换
     * 
     * @param ranges 距离数组（米），NaN或inf表示无效测量
     * @param angle_min 最小扫描角度（弧度）
     * @param angle_max 最大扫描角度（弧度）
     * @return 变换后的点集，每个点为(x, y)的世界坐标
     * 
     * @note 如果TF查询失败（例如坐标系不存在），返回空向量
     */
    std::vector<QPointF> transformLaserScanToMap(
        const std::vector<float>& ranges,
        float angle_min, float angle_max);
// 定义信号（声明）
Q_SIGNALS:
    // ============ ROS2生命周期信号 ============
    
    /** @brief ROS2系统已关闭 */
    void rosShutdown();
    
    /** @brief ROS2已连接 */
    void connected();
    
    /** @brief ROS2已断开连接 */
    void disconnected();
    
    // ============ 地图和定位信号 ============
    
    /**
     * @brief 接收到地图数据
     * 当/map话题有新数据时发出
     * @param width 地图宽度（像素）
     * @param height 地图高度（像素）
     * @param resolution 分辨率（m/像素）
     * @param data 占用网格数据，-1=未知，0=自由，100=占用
     * @param origin_x 地图原点X坐标（米）
     * @param origin_y 地图原点Y坐标（米）
     */
    void mapReceived(int width, int height, float resolution, 
                    const std::vector<int8_t>& data,
                    double origin_x, double origin_y);
    
    /**
     * @brief 机器人位置/方向已更新
     * 当/odom话题有新数据时发出（~50Hz）
     * @param x 机器人X坐标（米，map坐标系）
     * @param y 机器人Y坐标（米，map坐标系）
     * @param theta 机器人朝向角（弧度）
     */
    void positionUpdated(double x, double y, double theta);
    
    // ============ 导航信号 ============
    
    /** @brief Navigation2已接受导航目标，开始导航 */
    void navigationStarted();
    
    /**
     * @brief 导航已完成
     * @param success true表示成功到达目标，false表示失败/被取消
     */
    void navigationFinished(bool success);
    
    /**
     * @brief 导航进度反馈（实时）
     * Navigation2周期性发送反馈信息
     * @param current_x 当前位置X（米）
     * @param current_y 当前位置Y（米）
     * @param remaining_distance 剩余距离（米）
     */
    void navigationFeedback(double current_x, double current_y, 
                           double remaining_distance);
    
    /**
     * @brief 规划路径已接收
     * 当/plan话题有新数据时发出（导航时周期更新）
     * @param path 路径点序列
     */
    void pathReceived(const std::vector<QPointF>& path);
    
    /**
     * @brief 激光扫描数据已接收
     * 当/scan话题有新数据时发出（~10Hz）
     * @param ranges 距离数组（米）
     * @param angle_min 最小扫描角度（弧度）
     * @param angle_max 最大扫描角度（弧度）
     */
    void laserScanReceived(const std::vector<float>& ranges, 
                          float angle_min, float angle_max);

	// todo yolo 信号函数  --- 触发 将 字符串 、图片数据 传给 后面 qt的槽
	// 在 Q_SIGNALS 部分添加
	/**
 	* @brief YOLO检测结果（JSON）已接收
 	* @param json_str JSON格式的检测结果字符串
 	*/
	void yoloJsonReceived(const QString& json_str);

	/**
 	* @brief YOLO检测图像已接收
 	* @param image_data 图像数据（QImage格式）
 	*/
	void yoloImageReceived(const QImage& image_data);

	/**
     * @brief 日志消息
     * 系统各处发出日志信息（用于UI显示）
     * @param msg 日志文本
     */
    void logMessage(const QString& msg);

protected:
    /**
     * @brief 线程运行函数
     * 在独立线程中执行，运行ROS2事件循环
     * 此函数会一直阻塞直到ros::shutdown()被调用
     */
	// todo 这个 run() 为纯虚函数，需重新。。。 start()函数 为线程启动，调用这个 run()
    void run() override;   // todo← 线程的执行函数

private:
    // ============ 命令行参数 ============
    
    /** @brief 命令行参数个数 */
    int init_argc_;
    
    /** @brief 命令行参数数组 */
    char** init_argv_;
    
    // ============ ROS2核心 ============
    
    /** @brief ROS2节点对象（共享指针） */
    std::shared_ptr<rclcpp::Node> node_;
    
    /**
     * @brief 多线程执行器
     * 在run()中调用executor_->spin()运行ROS2事件循环
     */
	//todo 多线程池
    std::shared_ptr<rclcpp::executors::MultiThreadedExecutor> executor_;
    
    // ============ 发布者 ============
    
    /**
     * @brief /cmd_vel 发布者
     * 发布geometry_msgs::msg::Twist消息
     * 用途：发送机器人速度指令
     */
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;
    
    /**
     * @brief /goal_pose 发布者
     * 发布geometry_msgs::msg::PoseStamped消息
     * 用途：为某些导航系统发送目标点（legacy）
     */
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr goal_pose_pub_;
    
    /**
     * @brief /initialpose 发布者
     * 发布geometry_msgs::msg::PoseWithCovarianceStamped消息
     * 用途：初始化AMCL定位系统的初始位置和不确定性
     */
    rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr initial_pose_pub_;
    
    // ============ 订阅者 ============

	// todo Yolo 接收图片信息 <sensor_msgs/msg/Image.hpp>
	// rclcpp::Subscription<std_msgs::msg::String>::SharedPtr yoloJson_sub_;
	rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr yoloImage_sub_;

    /**
     * @brief /odom 订阅者
     * 订阅nav_msgs::msg::Odometry消息（~50Hz）
     * 来源：机器人里程计或模拟器
     * 作用：获取机器人位置和朝向
     */
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    
    /**
     * @brief /map 订阅者
     * 订阅nav_msgs::msg::OccupancyGrid消息（更新不频繁）
     * 来源：map_server或SLAM系统
     * 作用：获取环境地图用于显示
     */
    rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
    
    /**
     * @brief /scan 订阅者
     * 订阅sensor_msgs::msg::LaserScan消息（~10Hz）
     * 来源：激光雷达驱动或模拟器
     * 作用：获取激光扫描数据用于可视化
     */
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
    
    /**
     * @brief /plan 订阅者
     * 订阅nav_msgs::msg::Path消息（导航时周期更新）
     * 来源：Navigation2路径规划器
     * 作用：获取规划的导航路径用于显示
     */
    rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr plan_sub_;
    
    // ============ 坐标系变换 (TF2) ============
    
    /**
     * @brief TF2缓存
     * 存储最近一段时间内的所有坐标系变换信息
     * 允许查询历史变换（例如查询1秒前的变换）
     */
    std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
    
    /**
     * @brief TF2变换监听器
     * 后台监听/tf和/tf_static话题，更新tf_buffer_
     * 维护整个系统的坐标系变换树
     */
    std::unique_ptr<tf2_ros::TransformListener> tf_listener_;
    
    // ============ Navigation2 动作客户端 ============
    
    /** @brief NavigateToPose 动作类型别名 */
    using NavigateToPose = nav2_msgs::action::NavigateToPose;
    
    /** @brief 导航动作的目标句柄别名 */
    using GoalHandleNav = rclcpp_action::ClientGoalHandle<NavigateToPose>;
    
    /**
     * @brief navigate_to_pose 动作客户端
     * 用于与Navigation2系统通信
     * 发送导航目标 → 接收反馈 → 获得结果
     */
    rclcpp_action::Client<NavigateToPose>::SharedPtr nav_action_client_;
    
    // ============ 状态变量 ============
    
    /** @brief 当前是否正在导航 */
    bool is_navigating_;
    
    /** @brief 当前机器人位置（来自TF查询的map坐标系） */
    QPointF current_position_;
    
    /** @brief 当前机器人朝向角（弧度） */
    double current_orientation_;
    
    // ============ 回调函数 ============
	// todo yolo 回调
	void yoloJson_Callback(const std_msgs::msg::String::SharedPtr msg);
 	void yoloImage_Callback(const sensor_msgs::msg::Image::SharedPtr msg);


    /**
     * @brief /odom 话题回调
     * 当/odom有新消息时被调用
     * 功能：
     * 1. 从/odom中提取朝向角
     * 2. 通过TF查询获取map坐标系中的位置
     * 3. 发出positionUpdated()信号
     * @param msg /odom消息
     */
    void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg);
    
    /**
     * @brief /map 话题回调
     * 当/map有新消息时被调用
     * 功能：
     * 1. 提取地图参数（尺寸、分辨率、原点）
     * 2. 转换地图数据为std::vector
     * 3. 发出mapReceived()信号
     * @param msg /map消息
     */
    void mapCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg);
    
    /**
     * @brief /scan 话题回调
     * 当/scan有新消息时被调用
     * 功能：
     * 1. 转换激光扫描数据为std::vector
     * 2. 发出laserScanReceived()信号
     * @param msg /scan消息
     */
    void scanCallback(const sensor_msgs::msg::LaserScan::SharedPtr msg);
    
    /**
     * @brief /plan 话题回调
     * 当/plan有新消息时被调用
     * 功能：
     * 1. 转换路径点为QPointF向量
     * 2. 发出pathReceived()信号
     * @param msg /plan消息
     */
    void planCallback(const nav_msgs::msg::Path::SharedPtr msg);
    
    // ============ Navigation2 动作回调 ============
    
    /**
     * @brief 目标响应回调
     * 当Navigation2收到目标消息时被调用
     * 功能：
     * - 如果接受目标，发出navigationStarted()信号
     * - 如果拒绝目标，输出错误日志
     * @param future 包含GoalHandle的future对象
     */
    void goalResponseCallback(std::shared_future<GoalHandleNav::SharedPtr> future);
    
    /**
     * @brief 导航反馈回调
     * 在导航过程中周期性被调用（约1Hz）
     * 功能：
     * - 获取当前位置和剩余距离
     * - 发出navigationFeedback()信号供UI显示进度
     * @param goal_handle 动作目标句柄
     * @param feedback 包含当前位置和剩余距离的反馈信息
     */
    void feedbackCallback(GoalHandleNav::SharedPtr,
                         const std::shared_ptr<const NavigateToPose::Feedback> feedback);
    
    /**
     * @brief 导航结果回调
     * 当导航完成（成功、失败或取消）时被调用
     * 功能：
     * 1. 检查导航结果代码
     * 2. 输出相应的日志消息
     * 3. 发出navigationFinished(bool)信号
     * @param result 包含导航结果代码的结果信息
     */
    void resultCallback(const GoalHandleNav::WrappedResult& result);
};

#endif // ROS_NODE_HPP