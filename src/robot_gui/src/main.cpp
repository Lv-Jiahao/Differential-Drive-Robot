#include <QApplication>
#include "robot_gui/main_window.hpp"
#include <QPointF>
#include <vector>
#include <QImage>  // ← 添加这行

int main(int argc, char *argv[]) {
    qRegisterMetaType<std::vector<int8_t>>("std::vector<int8_t>");
    qRegisterMetaType<std::vector<float>>("std::vector<float>");
    qRegisterMetaType<std::vector<QPointF>>("std::vector<QPointF>");
    qRegisterMetaType<QImage>("QImage");  // ← 添加这行

    QApplication app(argc, argv);

    MainWindow window(argc, argv);
    window.show();

    return app.exec();
}