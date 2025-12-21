#include "robot_gui/main_window.hpp"
#include "ui_main_window.h"
#include <QMessageBox>
#include <QGraphicsEllipseItem>
#include <QGraphicsLineItem>
#include <QMouseEvent>
#include <QDateTime>
#include <QCheckBox>
#include <cmath>
#include <QGraphicsProxyWidget>        // ← 添加这个！

MainWindow::MainWindow(int argc, char** argv, QWidget *parent)
    : QMainWindow(parent)
    , ui(new Ui::MainWindow)
    , linear_speed_(0.05)   //固定的默认速度 直接初始化 给值
    , angular_speed_(0.05)
    , show_laser_scan_(false)
    , laser_offset_x_(0.0)
    , laser_offset_y_(0.0)
    , interaction_mode_(NONE) {

	// 创建UI文件中定义的所有控件，UI文件提供基础界面
    ui->setupUi(this);

    // 在堆内存上分配一个 RosNode 对象, 调用构造函数
    ros_node_ = std::make_unique<RosNode>(argc, argv);
    
    initUI();
    setupMapView();
	// todo yolo
	setupYoloView();
    connectSignals();
    
    if (!ros_node_->init()) {
        QMessageBox::critical(this, "错误", "无法初始化 ROS2 节点");
    }
    
    setWindowTitle("机器人导航控制面板");
}

MainWindow::~MainWindow() {
    if (ros_node_) {
        ros_node_->shutdown();
    }
    delete ui;
}

void MainWindow::initUI() {
	// 头文件设置的
    status_label_ = new QLabel("未连接");
    position_label_ = new QLabel("位置: (0.00, 0.00, 0.0°)");
	// 在主窗口的状态栏中添加一个自定义的标签控件
    statusBar()->addWidget(status_label_);
    statusBar()->addPermanentWidget(position_label_);
    
    map_width_ = 0;
    map_height_ = 0;
    map_resolution_ = 0.05;
    map_origin_x_ = 0.0;
    map_origin_y_ = 0.0;
    map_scale_factor_ = 1.0;
    robot_x_ = 0.0;
    robot_y_ = 0.0;
    robot_theta_ = 0.0;
    show_laser_scan_ = false;
    
    laser_offset_x_ = 0.0;
    laser_offset_y_ = 0.0;
    

    
    ui_update_timer_ = new QTimer(this);
    ui_update_timer_->start(100);
    connect(ui_update_timer_, &QTimer::timeout, 
            this, &MainWindow::updateStatusBar);
}
// todo yolo

void MainWindow::setupYoloView() {
  // 创建YOLO图像标签
    yoloImage_label_ = new QLabel(this);
    yoloImage_label_->setMinimumSize(640, 480);
    yoloImage_label_->setMaximumSize(640, 480);  // ← 同时设置最大尺寸
    yoloImage_label_->setAlignment(Qt::AlignCenter);
    yoloImage_label_->setStyleSheet(
        "QLabel {"
        "  border: 2px solid #333;"
        "  background-color: #000;"
        "  color: #fff;"
        "}"
    );
    yoloImage_label_->setText("等待YOLO检测图像...");
    yoloImage_label_->setScaledContents(true);

    // ========== 关键修改：直接设置为yoloView的中心widget ==========
    if (ui->yoloView) {
        // ========== 关键修改：移除QGraphicsView的所有边距和边框 ==========
        ui->yoloView->setStyleSheet(
            "QGraphicsView {"
            "  border: none;"
            "  padding: 0px;"
            "  margin: 0px;"
            "  background-color: #000;"
            "}"
        );
        
        // ========== 设置场景矩形和对齐 ==========
        ui->yoloView->setFrameShape(QFrame::NoFrame);  // ← 去掉边框
        ui->yoloView->setHorizontalScrollBarPolicy(Qt:: ScrollBarAlwaysOff);
        ui->yoloView->setVerticalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
        
        // ========== 创建容器并完全填充 ==========
        QWidget* container = new QWidget();
        container->setStyleSheet("background-color: #000; margin: 0px; padding: 0px;");
        
        QVBoxLayout* layout = new QVBoxLayout(container);
        layout->addWidget(yoloImage_label_);
        layout->setContentsMargins(0, 0, 0, 0);  // 去掉所有边距
        layout->setSpacing(0);                   // 去掉间距
        
        // ========== 设置viewport ==========
        ui->yoloView->setViewport(container);
        ui->yoloView->setAlignment(Qt::AlignLeft | Qt::AlignTop);  // ← 左上角对齐
    }

}
// void MainWindow::setupYoloView() {
// 	// 创建YOLO图像标签
// 	yoloImage_label_ = new QLabel(this);   // 创建 QLabel 对象
// 	yoloImage_label_->setMinimumSize(640, 480);      // ← 设置最小尺寸
// 	yoloImage_label_->setAlignment(Qt::AlignCenter);
//     yoloImage_label_->setStyleSheet(
//         "QLabel {"
//         "  border: 2px solid #333;"
//         "  background-color: #000;"
//         "  color: #fff;"
//         "}"
//     );
//     yoloImage_label_->setText("等待YOLO检测图像...");
//     yoloImage_label_->setScaledContents(false);  // 不自动缩放，由我们手动缩放

// 	// yoloJson_label_ = new QLabel(this);
//     // yoloJson_label_->setMinimumHeight(200);
//     // yoloJson_label_->setMaximumHeight(200);
//     // yoloJson_label_->setAlignment(Qt::AlignTop | Qt::AlignLeft);   // 内容顶、左对齐
//     // yoloJson_label_->setStyleSheet(
//     //     "QLabel {"
//     //     "  border: 1px solid #ccc;"
//     //     "  background-color: #fff;"
//     //     "  padding: 10px;"
//     //     "}"
//     // );
//     // yoloJson_label_->setText("等待YOLO检测结果...");
//     // yoloJson_label_->setWordWrap(true);

// 	// 将标签添加到UI中的yoloView 中
// 	if(ui->yoloView){
// 		yolo_scene_ = new QGraphicsScene(this);
// 		ui->yoloView->setScene(yolo_scene_);  // 设置场景到视图
//         // 创建代理widget
// 		QGraphicsProxyWidget* image_proxy = yolo_scene_->addWidget(yoloImage_label_);  // 将 QLabel 控件添加到场景
// 		//QGraphicsProxyWidget* json_proxy = yolo_scene_->addWidget(yoloJson_label_);

//         // 设置布局
//         // 设置位置：图像在上，结果在下
//         image_proxy->setPos(10, 20);
//         //json_proxy->setPos(10, 500);  // 图像高度480 + 间距20
// 	}
// }


void MainWindow::setupMapView() {
    map_scene_ = new QGraphicsScene(this);
    ui->mapView->setScene(map_scene_);
    ui->mapView->setRenderHint(QPainter::Antialiasing);
    ui->mapView->setDragMode(QGraphicsView::ScrollHandDrag);
    ui->mapView->setBackgroundBrush(QBrush(QColor(240, 240, 240)));

    ui->mapView->viewport()->installEventFilter(this);
    
    map_item_ = nullptr;
    robot_item_ = nullptr;
}

void MainWindow::connectSignals() {
    connect(ros_node_.get(), &RosNode::connected,
            this, &MainWindow::onRosConnected);
    connect(ros_node_.get(), &RosNode::disconnected,
            this, &MainWindow::onRosDisconnected);
    connect(ros_node_.get(), &RosNode::logMessage,
            this, &MainWindow::appendLog);
    
    connect(ros_node_.get(), &RosNode::mapReceived,
            this, &MainWindow::updateMap);

	 // todo yolo connect
	 connect(ros_node_.get(), &RosNode::yoloJsonReceived,
            this, &MainWindow::onYoloJsonReceived);

	connect(ros_node_.get(), &RosNode::yoloImageReceived,
            this, &MainWindow::onYoloImageReceived,Qt::QueuedConnection);

	// ③ 在main_window中连接信号到槽
    connect(ros_node_.get(), &RosNode::positionUpdated, // 信号，只需声明
            this, &MainWindow::updateRobotPose);  // 槽函数，需要实现
    connect(ros_node_.get(), &RosNode::pathReceived,
            this, &MainWindow::updatePath);
    connect(ros_node_.get(), &RosNode::laserScanReceived,
            this, &MainWindow::updateLaserScan);
    
    connect(ros_node_.get(), &RosNode::navigationStarted,
            this, &MainWindow::onNavigationStarted);
    connect(ros_node_.get(), &RosNode::navigationFinished,
            this, &MainWindow::onNavigationFinished);
    connect(ros_node_.get(), &RosNode::navigationFeedback,
            this, &MainWindow::updateNavigationFeedback);
    
    if (ui->setGoalButton) {
        connect(ui->setGoalButton, &QPushButton::clicked,
                this, &MainWindow::onSetGoalClicked);
    }
    if (ui->setInitPoseButton) {
        connect(ui->setInitPoseButton, &QPushButton::clicked,
                this, &MainWindow::onSetInitialPoseClicked);
    }
    if (ui->cancelNavButton) {
        connect(ui->cancelNavButton, &QPushButton::clicked,
                this, &MainWindow::onCancelNavigationClicked);
    }
    
    if (ui->forwardButton) connect(ui->forwardButton, &QPushButton::pressed,
            this, &MainWindow::onForwardPressed);
    if (ui->backwardButton) connect(ui->backwardButton, &QPushButton::pressed,
            this, &MainWindow::onBackwardPressed);
    if (ui->leftButton) connect(ui->leftButton, &QPushButton::pressed,
            this, &MainWindow::onLeftPressed);
    if (ui->rightButton) connect(ui->rightButton, &QPushButton::pressed,
            this, &MainWindow::onRightPressed);
    if (ui->stopButton) connect(ui->stopButton, &QPushButton::pressed,
            this, &MainWindow::onStopPressed);
    
    if (ui->forwardButton) connect(ui->forwardButton, &QPushButton::released,
            this, &MainWindow::onControlButtonReleased);
    if (ui->backwardButton) connect(ui->backwardButton, &QPushButton::released,
            this, &MainWindow::onControlButtonReleased);
    if (ui->leftButton) connect(ui->leftButton, &QPushButton::released,
            this, &MainWindow::onControlButtonReleased);
    if (ui->rightButton) connect(ui->rightButton, &QPushButton::released,
            this, &MainWindow::onControlButtonReleased);
    
    if (ui->showLaserCheckBox) {
        connect(ui->showLaserCheckBox, &QCheckBox::stateChanged,
                this, &MainWindow::onToggleLaserScan);
        appendLog("✓ 已连接激光雷达显示开关");
    } else {
        appendLog("⚠ 未找到激光雷达显示复选框");
    }
}
// todo yolo 的 qt: 槽函数
void MainWindow::onYoloImageReceived(const QImage& image) {
    if (!yoloImage_label_ || image.isNull()) {
        return;
    }
    
    QPixmap pixmap = QPixmap::fromImage(image);
    
    // ========== 获取实际可用空间 ==========
    QSize view_size = ui->yoloView->size();
    
    // ========== 缩放图像以填充整个区域 ==========
    pixmap = pixmap.scaled(view_size, 
                           Qt:: KeepAspectRatio,      // 保持宽高比
                           Qt::SmoothTransformation);
    
    yoloImage_label_->setPixmap(pixmap);
}

void MainWindow::onYoloJsonReceived(const QString& html_content) {
    if (!yoloJson_label_) {
        return;
    }
    yoloJson_label_->setText(html_content);
}


void MainWindow::updateMap(int width, int height, float resolution,
                           const std::vector<int8_t>& data,
                           double origin_x, double origin_y) {
    map_width_ = width;
    map_height_ = height;
    map_resolution_ = resolution;
    map_origin_x_ = origin_x;
    map_origin_y_ = origin_y;

    appendLog(QString("======== 地图更新 ========"));
    appendLog(QString("地图尺寸: %1 x %2 像素").arg(width).arg(height));
    appendLog(QString("分辨率: %1 m/像素").arg(resolution));
    appendLog(QString("地图原点: (%1, %2) 米").arg(origin_x, 0, 'f', 3).arg(origin_y, 0, 'f', 3));

    if (data.empty()) {
        appendLog("错误：地图数据为空");
        return;
    }

    if (width <= 0 || height <= 0) {
        appendLog("错误：地图尺寸无效");
        return;
    }

    map_image_ = QImage(width, height, QImage::Format_RGB32);

    int unknown_count = 0;
    int free_count = 0;
    int occupied_count = 0;

    for (int y = 0; y < height; ++y) {
        for (int x = 0; x < width; ++x) {
            int index = y * width + x;
            if (index >= (int)data.size()) continue;

            int8_t value = data[index];

            QRgb color;
            if (value == -1) {
                color = qRgb(200, 200, 200);
                unknown_count++;
            } else if (value == 0) {
                color = qRgb(255, 255, 255);
                free_count++;
            } else {
                int gray = 255 - (value * 255 / 100);
                color = qRgb(gray, gray, gray);
                occupied_count++;
            }

            map_image_.setPixel(x, height - 1 - y, color);
        }
    }

    appendLog(QString("地图统计 - 未知:%1, 自由:%2, 占用:%3")
             .arg(unknown_count).arg(free_count).arg(occupied_count));

    if (map_item_) {
        map_scene_->removeItem(map_item_);
        delete map_item_;
        map_item_ = nullptr;
    }

    map_scene_->clear();

    QPixmap pixmap = QPixmap::fromImage(map_image_);
    
    int view_width = ui->mapView->width();
    int view_height = ui->mapView->height();
    
    if (view_width > 0 && view_height > 0) {
        float scale_x = (float)view_width / width;
        float scale_y = (float)view_height / height;
        map_scale_factor_ = std::min(scale_x, scale_y) * 0.95f;
    } else {
        map_scale_factor_ = 1.0f;
    }

    pixmap = pixmap.scaledToWidth(width * map_scale_factor_, Qt::SmoothTransformation);
    
    map_item_ = map_scene_->addPixmap(pixmap);
    
    drawRobot();
}

void MainWindow::updateRobotPose(double x, double y, double theta) {
    robot_x_ = x;
    robot_y_ = y;
    robot_theta_ = theta;
    
    drawRobot();
    // 实时更新 机器人的位置坐标 label
    position_label_->setText(
        QString("位置: (%1, %2, %3°)")
        .arg(x, 0, 'f', 2)
        .arg(y, 0, 'f', 2)
        .arg(theta * 180.0 / M_PI, 0, 'f', 1)
    );
}

void MainWindow::drawRobot() {
    if (!map_scene_) return;
    
    if (robot_item_) {
        map_scene_->removeItem(robot_item_);
        delete robot_item_;
        robot_item_ = nullptr;
    }
    
    QPointF robot_scene_pos = mapToScene(robot_x_, robot_y_);
    
    QPolygonF robot_polygon;
    //todo 修改机器人大小
    double robot_size = 3.0;
    
    robot_polygon << QPointF(robot_size, 0)
                  << QPointF(-robot_size * 0.5, -robot_size)
                  << QPointF(-robot_size * 0.5, robot_size);
    
    QTransform transform;
    transform.rotate(robot_theta_ * 180.0 / M_PI);
    robot_polygon = transform.map(robot_polygon);
    
    robot_polygon.translate(robot_scene_pos.x(), robot_scene_pos.y());
    
    robot_item_ = map_scene_->addPolygon(robot_polygon,  // 绿色三角形的形状
                                         QPen(Qt::green, 1),   // 边框：绿色，1像素宽
                                         QBrush(Qt::green));   // 填充：绿色
}

void MainWindow::updatePath(const std::vector<QPointF>& path) {
    clearPath();
    
    for (size_t i = 0; i < path.size(); ++i) {
        QPointF scene_pos = mapToScene(path[i].x(), path[i].y());
        
        QGraphicsEllipseItem* point = map_scene_->addEllipse(
            scene_pos.x() - 2, scene_pos.y() - 2, 4, 4,
            QPen(Qt::blue), QBrush(Qt::blue));
        path_items_.push_back(point);
        
        if (i > 0) {
            QPointF prev_scene_pos = mapToScene(path[i-1].x(), path[i-1].y());
            QGraphicsLineItem* line = map_scene_->addLine(
                prev_scene_pos.x(), prev_scene_pos.y(),
                scene_pos.x(), scene_pos.y(),
                QPen(Qt::blue, 1));
            path_items_.push_back(line);
        }
    }
    
    appendLog(QString("导航路径: %1 个点").arg(path.size()));
}

void MainWindow::updateLaserScan(const std::vector<float>& ranges,
                                 float angle_min, float angle_max) {
    if (!show_laser_scan_) {
        return;
    }
    
    if (map_width_ <= 0 || map_height_ <= 0 || map_resolution_ <= 0) {
        return;
    }
    
    if (ranges.empty()) {
        return;
    }
    
    for (auto item : laser_items_) {
        map_scene_->removeItem(item);
        delete item;
    }
    laser_items_.clear();
    
    // 使用 ROS 节点的 TF 变换获取激光点
    if (!ros_node_) {
        return;
    }
    
    std::vector<QPointF> laser_points_map = 
        ros_node_->transformLaserScanToMap(ranges, angle_min, angle_max);
    
    int valid_count = 0;
    for (const auto& map_point : laser_points_map) {
        QPointF scene_pos = mapToScene(map_point.x(), map_point.y());
        
        QGraphicsEllipseItem* point = map_scene_->addEllipse(
            scene_pos.x() - 2, scene_pos.y() - 2, 4, 4,
            QPen(Qt::red, 1), QBrush(Qt::red));
        laser_items_.push_back(point);
        valid_count++;
    }
    
    static int log_count = 0;
    if (log_count++ % 50 == 0 && valid_count > 0) {
        appendLog(QString("激光扫描: %1 点").arg(valid_count));
    }
}

void MainWindow::clearPath() {
    for (auto item : path_items_) {
        map_scene_->removeItem(item);
        delete item;
    }
    path_items_.clear();
    
    for (auto item : laser_items_) {
        map_scene_->removeItem(item);
        delete item;
    }
    laser_items_.clear();
}

void MainWindow::drawPath() {
}

void MainWindow::onToggleLaserScan(bool checked) {
    show_laser_scan_ = checked;
    if (checked) {
        appendLog("✓ 激光雷达显示已开启");
    } else {
        appendLog("✗ 激光雷达显示已关闭");
        for (auto item : laser_items_) {
            map_scene_->removeItem(item);
            delete item;
        }
        laser_items_.clear();
    }
}

QPointF MainWindow::mapToScene(double x, double y) {
    if (map_resolution_ <= 0) map_resolution_ = 0.05;
    if (map_scale_factor_ <= 0) map_scale_factor_ = 1.0;
    if (map_width_ <= 0 || map_height_ <= 0) return QPointF(0, 0);
    
    double x_from_origin = x - map_origin_x_;
    double y_from_origin = y - map_origin_y_;
    
    double pixel_x = x_from_origin / map_resolution_;
    double pixel_y = map_height_ - 1 - (y_from_origin / map_resolution_);
    
    double scene_x = pixel_x * map_scale_factor_;
    double scene_y = pixel_y * map_scale_factor_;
    
    return QPointF(scene_x, scene_y);
}

QPointF MainWindow::sceneToMap(const QPointF& scene_point) {
    if (map_resolution_ <= 0) map_resolution_ = 0.05;
    if (map_scale_factor_ <= 0) map_scale_factor_ = 1.0;
    if (map_width_ <= 0 || map_height_ <= 0) return QPointF(0, 0);
    
    double pixel_x = scene_point.x() / map_scale_factor_;
    double pixel_y = scene_point.y() / map_scale_factor_;
    
    double x_from_origin = pixel_x * map_resolution_;
    double y_from_origin = (map_height_ - 1 - pixel_y) * map_resolution_;
    
    double map_x = x_from_origin + map_origin_x_;
    double map_y = y_from_origin + map_origin_y_;
    
    return QPointF(map_x, map_y);
}

void MainWindow::onRosConnected() {
    appendLog("✓ ROS 已连接");
    status_label_->setText("已连接");
}

void MainWindow::onRosDisconnected() {
    appendLog("✗ ROS 已断开连接");
    status_label_->setText("未连接");
}

void MainWindow::onSetGoalClicked() {
    interaction_mode_ = SET_GOAL;
    appendLog("点击地图设置导航目标");
}

void MainWindow::onSetInitialPoseClicked() {
    interaction_mode_ = SET_INITIAL_POSE;
    appendLog("点击地图设置初始位置");
}

void MainWindow::onCancelNavigationClicked() {
    ros_node_->cancelNavigation();
}

void MainWindow::onNavigationStarted() {
    appendLog("导航已开始");
}

void MainWindow::onNavigationFinished(bool success) {
    if (success) {
        appendLog("✓ 导航成功");
    } else {
        appendLog("✗ 导航失败或被取消");
    }
}

void MainWindow::updateNavigationFeedback(double x, double y, double distance) {
    static int count = 0;
    if (count++ % 20 == 0) {
        appendLog(QString("导航中: 剩余 %1 米").arg(distance, 0, 'f', 2));
    }
}

void MainWindow::onForwardPressed() {
    ros_node_->publishVelocity(linear_speed_, 0.0);
}

void MainWindow::onBackwardPressed() {
    ros_node_->publishVelocity(-linear_speed_, 0.0);
}

void MainWindow::onLeftPressed() {
    ros_node_->publishVelocity(0.0, angular_speed_);
}

void MainWindow::onRightPressed() {
    ros_node_->publishVelocity(0.0, -angular_speed_);
}

void MainWindow::onStopPressed() {
    ros_node_->stopRobot();
}

void MainWindow::onControlButtonReleased() {
    ros_node_->stopRobot();
}
// 信号函数，打印日志
void MainWindow::appendLog(const QString& msg) {
    if (ui->logTextEdit) {
		// ↑ 获取当前时间，转换成格式"14:35:42"
        QString timestamp = QDateTime::currentDateTime().toString("hh:mm:ss");
		// ↑ 把时间戳和消息合并，添加到文本框
        ui->logTextEdit->append(QString("[%1] %2").arg(timestamp).arg(msg));
    }
}

void MainWindow::updateControlPanel() {
}

void MainWindow::updateStatusBar() {
}

void MainWindow::closeEvent(QCloseEvent *event) {
    if (ros_node_) {
        ros_node_->shutdown();
    }
    QMainWindow::closeEvent(event);
}

bool MainWindow::eventFilter(QObject *obj, QEvent *event) {
    if (obj == ui->mapView->viewport() && event->type() == QEvent::MouseButtonPress) {
        QMouseEvent *mouseEvent = static_cast<QMouseEvent*>(event);
        QPointF scene_pos = ui->mapView->mapToScene(mouseEvent->pos());
        QPointF map_pos = sceneToMap(scene_pos);
        
        if (interaction_mode_ == SET_GOAL) {
            appendLog(QString("目标: (%1, %2)").arg(map_pos.x(), 0, 'f', 2).arg(map_pos.y(), 0, 'f', 2));
            ros_node_->setNavigationGoal(map_pos.x(), map_pos.y(), 0.0);
            interaction_mode_ = NONE;
        } else if (interaction_mode_ == SET_INITIAL_POSE) {
            appendLog(QString("初始位置: (%1, %2)").arg(map_pos.x(), 0, 'f', 2).arg(map_pos.y(), 0, 'f', 2));
            ros_node_->setInitialPose(map_pos.x(), map_pos.y(), 0.0);
            interaction_mode_ = NONE;
        }
    }
    
    return QMainWindow::eventFilter(obj, event);
}

void MainWindow::wheelEvent(QWheelEvent *event) {
    int numDegrees = event->angleDelta().y() / 8;
    int numSteps = numDegrees / 15;
    
    float zoom_factor = 1.1f;
    if (numSteps > 0) {
        ui->mapView->scale(zoom_factor, zoom_factor);
    } else if (numSteps < 0) {
        ui->mapView->scale(1.0f / zoom_factor, 1.0f / zoom_factor);
    }
}