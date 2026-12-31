#include <QApplication>
#include "telemetry_bridge.hpp"
#include <QScreen>
#include <QSlider>
#include <QVBoxLayout>
#include <QWidget>
#include <QLabel>
#include <QOpenGLWidget>
#include <QTimer>
#include <cmath>
#include "compensator.hpp"

class VolumeViewport final : public QOpenGLWidget {
public:
    explicit VolumeViewport(QWidget* parent = nullptr) : QOpenGLWidget(parent) {
        coeffs_.gain = 1.0;
        coeffs_.b0 = 1.05;
        coeffs_.b1 = -0.95;
        coeffs_.a1 = -0.90;
    }

    void setTargetYawDeg(double deg) { target_yaw_ = deg; }
    double filteredYawDeg() const { return current_yaw_; }

protected:
    void paintGL() override {
        current_yaw_ = mmr::step_lead_lag(coeffs_, state_, target_yaw_);
        const float rad = static_cast<float>(current_yaw_ * M_PI / 180.0);

        glClearColor(0.08f, 0.10f, 0.13f, 1.0f);
        glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

        glMatrixMode(GL_PROJECTION);
        glLoadIdentity();
        glOrtho(-1.5, 1.5, -1.5, 1.5, -5.0, 5.0);

        glMatrixMode(GL_MODELVIEW);
        glLoadIdentity();
        glRotatef(25.0f, 1.0f, 0.0f, 0.0f);
        glRotatef(static_cast<float>(current_yaw_), 0.0f, 1.0f, 0.0f);

        // Wireframe bounding volume representing a 3D MRI/DICOM ROI box
        glColor3f(0.25f, 0.85f, 0.75f);
        glBegin(GL_LINE_LOOP);
        glVertex3f(-0.6f, -0.6f,  0.6f);
        glVertex3f( 0.6f, -0.6f,  0.6f);
        glVertex3f( 0.6f,  0.6f,  0.6f);
        glVertex3f(-0.6f,  0.6f,  0.6f);
        glEnd();

        // Target needle vector indicator
        glColor3f(0.98f, 0.62f, 0.12f);
        glBegin(GL_LINES);
        glVertex3f(0.0f, 0.0f, 0.0f);
        glVertex3f(0.9f * std::sin(rad), 0.2f, 0.9f * std::cos(rad));
        glEnd();
    }

private:
    mmr::LeadLagCoeffs coeffs_{};
    mmr::LeadLagState state_{};
    double target_yaw_{0.0};
    double current_yaw_{0.0};
};

int main(int argc, char** argv) {
    QApplication app(argc, argv);

    QWidget win;
    win.setWindowTitle("MMR 3D ROI & Lead-Lag Control Prototype");
    auto* layout = new QVBoxLayout(&win);

    auto* view = new VolumeViewport(&win);
    view->setMinimumSize(640, 420);
    layout->addWidget(view);

    auto* status = new QLabel("Target Yaw: 0 deg | Compensated: 0 deg", &win);
    layout->addWidget(status);

    auto* slider = new QSlider(Qt::Horizontal, &win);
    slider->setRange(-180, 180);
    layout->addWidget(slider);

    QObject::connect(slider, &QSlider::valueChanged, [&](int val) {
        view->setTargetYawDeg(static_cast<double>(val));
    });

    QTimer timer;
    QObject::connect(&timer, &QTimer::timeout, [&]() {
        view->update();
        status->setText(QString("Target Yaw: %1 deg | Compensated: %2 deg")
                            .arg(slider->value())
                            .arg(view->filteredYawDeg(), 0, 'f', 1));
    });
    timer.start(33);  // ~30 Hz UI refresh

    win.setWindowState((win.windowState() & ~Qt::WindowMinimized) | Qt::WindowMaximized);
    mmr::TelemetryBridge bridge;
    QString dev_path;
    const QStringList args = QCoreApplication::arguments();
    if (args.size() > 1) {
        dev_path = args.at(1);
        bridge.attach(dev_path);
    }
    auto* telem_timer = new QTimer(&win);
    QObject::connect(telem_timer, &QTimer::timeout, &win, [&]() {
        const auto st = bridge.poll();
        if (st.serial_enabled && st.frames_rx > 0 && !st.link_stale) {
            win.setWindowTitle(
                QStringLiteral("MMR 3D ROI & Lead-Lag Control Prototype — %1")
                    .arg(mmr::TelemetryBridge::format_status(st, dev_path)));
        } else if (st.serial_enabled) {
            win.setWindowTitle(
                QStringLiteral("MMR 3D ROI & Lead-Lag Control Prototype — %1")
                    .arg(mmr::TelemetryBridge::format_status(st, dev_path)));
        }
    });
    telem_timer->start(50);
    win.show();
    QTimer::singleShot(50, &win, [&win]() {
        win.showMaximized();
    });
    return app.exec();
}
