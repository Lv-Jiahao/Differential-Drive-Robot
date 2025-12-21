/**
 * @file main_window.hpp
 * @brief 机器人导航控制GUI主窗口类
 * 
 * 负责管理整个Qt应用的主窗口界面，包括：
 * - 地图显示与更新
 * - 机器人位置与方向显示
 * - 激光雷达扫描数据可视化
 * - 导航路径显示
 * - 用户交互（设置目标点、初始位置等）
 * - ROS2通信集成
 */

#ifndef MAIN_WINDOW_HPP
#define MAIN_WINDOW_HPP

#include <QMainWindow>
#include <QLabel>
#include <QTimer>
#include <QPushButton>
#include <QGraphicsScene>
#include <QGraphicsView>
#include <QGraphicsPixmapItem>
#include <QImage>
#include <memory>
#include <QGraphicsProxyWidget>      // ← 添加这个！
#include "robot_gui/ros_node.hpp"

QT_BEGIN_NAMESPACE
namespace Ui { class MainWindow; }
QT_END_NAMESPACE

/**
 * @class MainWindow
 * @brief 机器人导航控制面板主窗口
 * 
 * 这个类是整个GUI应用的核心，负责：
 * 1. UI界面的初始化和管理
 * 2. 与ROS2节点的通信（通过信号槽）
 * 3. 地图和机器人状态的实时显示
 * 4. 用户交互事件的处理
 * 5. 坐标系转换（地图坐标 ↔ 场景坐标）
 */
class MainWindow : public QMainWindow {
    Q_OBJECT

public:
    /**
     * @brief 构造函数
     * @param argc ROS2命令行参数个数
     * @param argv ROS2命令行参数数组
     * @param parent 父窗口指针（默认为nullptr）
     */
    MainWindow(int argc, char** argv, QWidget *parent = nullptr);
    
    /**
     * @brief 析构函数
     * 清理ROS2资源和图形项
     */
    ~MainWindow();

protected:
    /**
     * @brief 鼠标滚轮事件处理
     * 实现地图缩放功能（向上滚动放大，向下滚动缩小）
     * @param event 滚轮事件
     */
    void wheelEvent(QWheelEvent *event) override;

// 槽函数 定义
private Q_SLOTS:
    // ============ ROS2 连接相关 ============
    
    /**
     * @brief ROS2已连接时的槽函数
     * 更新状态栏显示为"已连接"
     */
    void onRosConnected();
    
    /**
     * @brief ROS2已断开连接时的槽函数
     * 更新状态栏显示为"未连接"
     */
    void onRosDisconnected();
    
    // ============ 地图与定位相关 ============
    
    /**
     * @brief 接收并显示地图数据
     * 将OccupancyGrid地图转换为QImage并显示在场景中
     * @param width 地图宽度（像素）
     * @param height 地图高度（像素）
     * @param resolution 分辨率（m/像素）
     * @param data 占用网格数据 (0=自由, 100=占用, -1=未知)
     * @param origin_x 地图原点X坐标（米）
     * @param origin_y 地图原点Y坐标（米）
     */
    void updateMap(int width, int height, float resolution, 
                  const std::vector<int8_t>& data,
                  double origin_x, double origin_y);
    
    /**
     * @brief 更新机器人位置与方向
     * 重绘机器人（绿色三角形），并更新状态栏位置显示
     * @param x 机器人X坐标（米，map坐标系）
     * @param y 机器人Y坐标（米，map坐标系）
     * @param theta 机器人朝向角（弧度）
     */
    void updateRobotPose(double x, double y, double theta);
    
    /**
     * @brief 更新导航路径
     * 在地图上绘制从当前位置到目标位置的规划路径（蓝色点和线）
     * @param path 路径点列表
     */
    void updatePath(const std::vector<QPointF>& path);
    
    // ============ 导航交互相关 ============
    
    /**
     * @brief "设置目标"按钮点击事件
     * 进入目标点设置模式，用户点击地图选择目标位置
     */
    void onSetGoalClicked();
    
    /**
     * @brief "设置初始位置"按钮点击事件
     * 进入初始位置设置模式，用户点击地图设置机器人初始位置
     */
    void onSetInitialPoseClicked();
    
    /**
     * @brief "取消导航"按钮点击事件
     * 向Navigation2发送取消命令，停止当前导航任务
     */
    void onCancelNavigationClicked();
    
    /**
     * @brief 导航已启动时的槽函数
     * 在日志中记录导航开始
     */
    void onNavigationStarted();
    
    /**
     * @brief 导航完成时的槽函数
     * @param success true表示导航成功到达目标，false表示失败或被取消
     */
    void onNavigationFinished(bool success);
    
    /**
     * @brief 导航进度反馈
     * 实时显示距离目标还剩多远
     * @param x 当前位置X坐标
     * @param y 当前位置Y坐标
     * @param distance 剩余距离（米）
     */
    void updateNavigationFeedback(double x, double y, double distance);
    
    // ============ 移动控制相关 ============
    
    /**
     * @brief 前进按钮按下事件
     * 发布正向速度指令
     */
    void onForwardPressed();
    
    /**
     * @brief 后退按钮按下事件
     * 发布反向速度指令
     */
    void onBackwardPressed();
    
    /**
     * @brief 左转按钮按下事件
     * 发布左转角速度指令
     */
    void onLeftPressed();
    
    /**
     * @brief 右转按钮按下事件
     * 发布右转角速度指令
     */
    void onRightPressed();
    
    /**
     * @brief 停止按钮按下事件
     * 停止机器人运动（速度为0）
     */
    void onStopPressed();
    
    /**
     * @brief 控制按钮释放事件
     * 用户松开方向按钮时调用，停止机器人运动
     */
    void onControlButtonReleased();
    
    // ============ 激光雷达相关 ============
    
    /**
     * @brief 更新激光扫描数据显示
     * 将激光扫描数据通过TF变换到map坐标系，并在地图上显示为红色点
     * @param ranges 激光扫描距离数组
     * @param angle_min 最小扫描角度（弧度）
     * @param angle_max 最大扫描角度（弧度）
     */
    void updateLaserScan(const std::vector<float>& ranges, 
                        float angle_min, float angle_max);
    
    /**
     * @brief 激光雷达显示开关状态变化
     * 打开/关闭激光扫描数据的显示
     * @param checked true表示显示激光数据，false表示隐藏
     */
    void onToggleLaserScan(bool checked);
    
    // ============ 其他 ============
    
    /**
     * @brief 在日志文本框中添加消息
     * 自动添加时间戳
     * @param msg 要添加的消息文本
     */
    void appendLog(const QString& msg);
    
    /**
     * @brief 更新控制面板
     * 刷新速度滑块等控制面板元素
     */
    void updateControlPanel();
    
    /**
     * @brief 更新状态栏
     * 定时更新状态栏信息（定时器触发）
     */
    void updateStatusBar();
	// todo  yolo的槽函数
	/**
     * @brief 显示YOLO检测结果（JSON）
     * @param html_content HTML格式的检测结果
     */
    void onYoloJsonReceived(const QString& json_str);
	/**
     * @brief 显示YOLO检测图像
     * @param image 检测结果图像
     */
	void onYoloImageReceived(const QImage& image_data);

protected:
    /**
     * @brief 窗口关闭事件处理
     * 安全关闭ROS2节点
     * @param event 关闭事件
     */
    void closeEvent(QCloseEvent *event) override;
    
    /**
     * @brief 事件过滤器
     * 处理地图视图中的鼠标点击事件（用于设置目标点或初始位置）
     * @param obj 发送事件的对象
     * @param event 事件指针
     * @return true表示事件已处理，false表示继续传播
     */
    bool eventFilter(QObject *obj, QEvent *event) override;

private:
    // ============ UI相关 ============
    
    /** @brief UI界面对象指针（Qt Designer生成） */
    Ui::MainWindow *ui;
    
    /** @brief ROS2节点管理器（独占指针） */
    std::unique_ptr<RosNode> ros_node_;
    
    /** @brief yolo图像检测 场景 */
    QGraphicsScene* yolo_scene_;

    // ============ 图形场景与项 ============
    
    /** @brief 地图显示的图形场景 */
    QGraphicsScene* map_scene_;
    
    /** @brief 地图像素项 */
    QGraphicsPixmapItem* map_item_;
    
    /** @brief 机器人图形项（绿色三角形表示位置和方向） */
    QGraphicsPolygonItem* robot_item_;
    
    /** @brief 导航路径上的所有图形项（点和连接线） */
    std::vector<QGraphicsItem*> path_items_;
    
    /** @brief 激光扫描点的图形项（红色小圆点） */
    std::vector<QGraphicsItem*> laser_items_;
    
    // ============ 地图信息 ============
    
    /** @brief 地图宽度（像素） */
    int map_width_;
    
    /** @brief 地图高度（像素） */
    int map_height_;
    
    /** @brief 地图原点X坐标（米） */
    double map_origin_x_;
    
    /** @brief 地图原点Y坐标（米） */
    double map_origin_y_;
    
    /** @brief 地图分辨率（m/像素） */
    float map_resolution_;
    
    /** @brief 地图缩放因子（用于适配窗口大小） */
    float map_scale_factor_;
    
    /** @brief 地图的QImage表示（用于绘制） */
    QImage map_image_;
    
    // ============ 机器人状态 ============  void MainWindow::updateRobotPose(double x, double y, double theta)
    /** @brief 机器人X坐标（米，map坐标系） */
    double robot_x_;
    
    /** @brief 机器人Y坐标（米，map坐标系） */
    double robot_y_;
    
    /** @brief 机器人朝向角（弧度） */
    double robot_theta_;
    
    // ============ 速度控制 ============
    
    /** @brief 线性速度（m/s） */
    double linear_speed_;
    
    /** @brief 角速度（rad/s） */
    double angular_speed_;
    
    // ============ 激光雷达 ============
    
    /** @brief 是否显示激光扫描数据 */
    bool show_laser_scan_;
    
    /** @brief 激光传感器相对机器人中心的X偏移（米） */
    double laser_offset_x_;
    
    /** @brief 激光传感器相对机器人中心的Y偏移（米） */
    double laser_offset_y_;
    
    // ============ 用户交互 ============
    
    /**
     * @enum InteractionMode
     * @brief 用户交互模式
     */
    enum InteractionMode {
        NONE,                ///< 无交互
        SET_GOAL,            ///< 设置导航目标
        SET_INITIAL_POSE     ///< 设置初始位置
    };
    
    /** @brief 当前交互模式 */
    InteractionMode interaction_mode_;
    
    /** @brief 鼠标点击起始点（场景坐标） */
    QPointF click_start_point_;
    
    // ============ 状态栏 ============
    
    /** @brief ROS连接状态标签 */
    QLabel* status_label_;
    
    /** @brief 机器人位置显示标签 */
    QLabel* position_label_;
    
    /** @brief UI更新计时器 */
    QTimer* ui_update_timer_;

	// todo Yolo 界面显示
	// int yoloView_width_;   // yolo 界面宽度
	// int yoloView_height_;  // yolo 界面高度
	/** @brief YOLO检测图像显示标签 */
	QLabel* yoloImage_label_;     // yolo 标签
	/** @brief YOLO检测结果显示标签（HTML格式） */
	QLabel* yoloJson_label_;

	void setupYoloView();  // yolo




    // ============ 私有方法 ============
    
    /**
     * @brief 初始化用户界面
     * 设置所有UI元素的初始值和连接
     */
    void initUI();
    
    /**
     * @brief 连接所有信号和槽
     * 建立ROS节点与UI的通信连接
     */
    void connectSignals();




    /**
     * @brief 设置地图显示视图
     * 初始化QGraphicsView和QGraphicsScene
     */
    void setupMapView();
    
    /**
     * @brief 将地图坐标转换为场景坐标
     * 用于在QGraphicsScene中绘制地图上的元素
     * 公式：
     *   x_pixel = (x - map_origin_x) / map_resolution
     *   y_pixel = (map_height - 1) - (y - map_origin_y) / map_resolution  // Y轴翻转
     *   scene_x = x_pixel * map_scale_factor
     *   scene_y = y_pixel * map_scale_factor
     * @param x 地图坐标X（米）
     * @param y 地图坐标Y（米）
     * @return 对应的场景坐标
     */
    QPointF mapToScene(double x, double y);
    
    /**
     * @brief 将场景坐标转换为地图坐标
     * 用于处理用户在地图上的点击事件
     * 是mapToScene的反向过程
     * @param scene_point 场景坐标
     * @return 对应的地图坐标
     */
    QPointF sceneToMap(const QPointF& scene_point);
    
    /**
     * @brief 绘制机器人
     * 在地图上绘制绿色三角形表示机器人位置和朝向
     */
    void drawRobot();
    
    /**
     * @brief 绘制导航路径
     * 绘制从当前位置到目标位置的蓝色路径
     */
    void drawPath();
    
    /**
     * @brief 绘制激光扫描数据
     * （已弃用，使用updateLaserScan代替）
     */
    void drawLaserScan();
    
    /**
     * @brief 清除所有路径和激光扫描点
     * 移除并删除path_items_和laser_items_中的所有项
     */
    void clearPath();
};

#endif // MAIN_WINDOW_HPP