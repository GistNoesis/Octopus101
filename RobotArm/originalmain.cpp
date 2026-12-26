#include <QApplication>
#include <QWidget>
#include <QGridLayout>
#include <QVBoxLayout>
#include <QHBoxLayout>
#include <QSlider>
#include <QLabel>
#include <QLineEdit>
#include <QPushButton>
#include <QTimer>
#include <QMessageBox>
#include <QCloseEvent>
#include <cstdint>

#include <scservo/SCServo.h>

// ──────────────────────────────────────────────────
//  Configuration
// ──────────────────────────────────────────────────
static constexpr int  NUM_SERVOS  = 6;
static constexpr int  TICK_MS     = 20;       // 50 Hz
static constexpr int  POS_MIN     = 0;
static constexpr int  POS_MAX     = 4095;     // 4096-step encoder
static constexpr u16  CMD_SPEED   = 2400;     // steps/s
static constexpr u8   CMD_ACC     = 50;       // 50 × 100 steps/s²

// Torque-enable register.
// Adjust if your servo model uses a different address.
// Common Feetech STS/SMS addresses: 0x54, 0x2A, 0x6C
static constexpr u8   REG_TQ_ON   = 0x54;

static uint8_t SERVO_IDS[NUM_SERVOS] = {1, 2, 3, 4, 5, 6};
static int     BAUD = 1000000;

// ── file-scope: zero-initialized ──
SMS_STS sm_st;

// ──────────────────────────────────────────────────
//  Window
// ──────────────────────────────────────────────────
class ServoMonitor : public QWidget {
    Q_OBJECT

public:
    explicit ServoMonitor() {
        setWindowTitle("Servo Monitor — 6× SMS/STS  @ 50 Hz");
        resize(840, 380);

        // ── Top bar ──────────────────────────────
        portEdit = new QLineEdit("/dev/ttyACM0");
        portEdit->setPlaceholderText("e.g. /dev/ttyACM0");
        portEdit->setFixedWidth(160);

        btnConnect   = new QPushButton("Connect");
        btnRelease   = new QPushButton("Release All");
        btnEnable    = new QPushButton("Enable All");
        btnRelease->setEnabled(false);
        btnEnable->setEnabled(false);
        statusLbl    = new QLabel("Disconnected");

        auto *top = new QHBoxLayout;
        top->addWidget(new QLabel("Serial:"));
        top->addWidget(portEdit);
        top->addWidget(btnConnect);
        top->addSpacing(20);
        top->addWidget(btnEnable);
        top->addWidget(btnRelease);
        top->addStretch();
        top->addWidget(statusLbl);

        // ── Grid ─────────────────────────────────
        auto *grid = new QGridLayout;
        grid->setSpacing(5);
        grid->addWidget(new QLabel("<b>Servo</b>"),                         0, 0);
        grid->addWidget(new QLabel("<b>Position (drag to command)</b>"),    0, 1);
        grid->addWidget(new QLabel("<b>Value</b>"),                         0, 2);
        grid->addWidget(new QLabel("<b>Speed</b>"),                         0, 3);
        grid->addWidget(new QLabel("<b>Zero</b>"),                          0, 4);

        for (int i = 0; i < NUM_SERVOS; ++i) {
            int row = i + 1;

            grid->addWidget(new QLabel(QString("ID %1").arg(SERVO_IDS[i])), row, 0);

            posSlider[i] = new QSlider(Qt::Horizontal);
            posSlider[i]->setRange(POS_MIN, POS_MAX);
            posSlider[i]->setValue(0);
            posSlider[i]->setEnabled(false);
            grid->addWidget(posSlider[i], row, 1);

            posLabel[i] = new QLabel("0");
            posLabel[i]->setAlignment(Qt::AlignRight | Qt::AlignVCenter);
            posLabel[i]->setMinimumWidth(55);
            grid->addWidget(posLabel[i], row, 2);

            spdLabel[i] = new QLabel("0");
            spdLabel[i]->setAlignment(Qt::AlignRight | Qt::AlignVCenter);
            spdLabel[i]->setMinimumWidth(55);
            grid->addWidget(spdLabel[i], row, 3);

            btnZero[i] = new QPushButton("Set Zero");
            btnZero[i]->setEnabled(false);
            grid->addWidget(btnZero[i], row, 4);

            // ── Slider signals ──
            int idx = i;

            connect(posSlider[i], &QSlider::sliderPressed,
                    this, [this, idx]() { userAdjusting[idx] = true; });

            connect(posSlider[i], &QSlider::sliderMoved,
                    this, [this, idx](int pos) {
                        userAdjusting[idx] = true;
                        writePosition(idx, pos);
                    });

            connect(posSlider[i], &QSlider::sliderReleased,
                    this, [this, idx]() { userAdjusting[idx] = false; });

            // ── Set Zero button ──
            connect(btnZero[i], &QPushButton::clicked,
                    this, [this, idx]() { doSetZero(idx); });
        }

        grid->setColumnStretch(1, 3);

        // ── Assemble ─────────────────────────────
        auto *main = new QVBoxLayout(this);
        main->addLayout(top);
        main->addLayout(grid);
        main->addStretch();

        // ── 50 Hz timer ──────────────────────────
        timer = new QTimer(this);
        connect(timer, &QTimer::timeout, this, &ServoMonitor::tick);

        connect(btnConnect, &QPushButton::clicked,
                this, &ServoMonitor::toggleConnection);
        connect(btnRelease, &QPushButton::clicked,
                this, &ServoMonitor::releaseAll);
        connect(btnEnable,  &QPushButton::clicked,
                this, &ServoMonitor::enableAll);
    }

    ~ServoMonitor() override { shutdown(); }

protected:
    void closeEvent(QCloseEvent *ev) override {
        shutdown();
        QWidget::closeEvent(ev);
    }

private slots:
    // ── Connect / Disconnect ────────────────────
    void toggleConnection() {
        if (!connected) {
            std::string port = portEdit->text().toStdString();
            if (!sm_st.begin(BAUD, port.c_str())) {
                QMessageBox::critical(this, "Error",
                    "Failed to open serial port.\n"
                    "Check:  sudo chmod 666 " + portEdit->text());
                return;
            }
            sm_st.syncReadBegin(NUM_SERVOS, sizeof(rxPacket));

            connected    = true;
            btnConnect->setText("Disconnect");
            btnRelease->setEnabled(true);
            btnEnable->setEnabled(true);
            statusLbl->setText("Connected  @ 1 000 000 baud");
            portEdit->setEnabled(false);
            for (int i = 0; i < NUM_SERVOS; ++i) {
                posSlider[i]->setEnabled(true);
                btnZero[i]->setEnabled(true);
            }
            timer->start(TICK_MS);
        } else {
            shutdown();
            btnConnect->setText("Connect");
            btnRelease->setEnabled(false);
            btnEnable->setEnabled(false);
            statusLbl->setText("Disconnected");
            portEdit->setEnabled(true);
        }
    }

    // ── 50 Hz read ──────────────────────────────
    void tick() {
        if (!connected) return;

        sm_st.syncReadPacketTx(
            SERVO_IDS,
            (u8)NUM_SERVOS,
            SMS_STS_PRESENT_POSITION_L,
            (u8)sizeof(rxPacket));

        for (int i = 0; i < NUM_SERVOS; ++i) {
            if (!sm_st.syncReadPacketRx(SERVO_IDS[i], rxPacket)) {
                posLabel[i]->setText("ERR");
                spdLabel[i]->setText("ERR");
                continue;
            }

            int16_t pos = sm_st.syncReadRxPacketToWrod(15);
            int16_t spd = sm_st.syncReadRxPacketToWrod(15);

            if (!userAdjusting[i])
                posSlider[i]->setValue(pos);

            posLabel[i]->setText(QString::number(pos));
            spdLabel[i]->setText(QString::number(spd));
        }
    }

    // ── Release all motors (torque off) ─────────
    void releaseAll() {
        if (!connected) return;
        for (int i = 0; i < NUM_SERVOS; ++i)
            sm_st.EnableTorque(SERVO_IDS[i], 0);   // ← free-moving
        statusLbl->setText("All motors released (torque OFF)");
    }

    // ── Enable all motors (torque on) ───────────
    void enableAll() {
        if (!connected) return;
        for (int i = 0; i < NUM_SERVOS; ++i)
            sm_st.EnableTorque(SERVO_IDS[i], 1);   // ← locked in place
        statusLbl->setText("All motors enabled (torque ON)");
    }


    // ── Calibrate one servo to zero ─────────────
    void doSetZero(int idx) {
        if (!connected) return;

        int ret = QMessageBox::question(this, "Set Zero",
            QString("Calibrate servo ID %1 to zero?\n\n"
                    "The current position will become the new logical zero.\n"
                    "This is written to EEPROM and persists across power cycles.")
                .arg(SERVO_IDS[idx]),
            QMessageBox::Yes | QMessageBox::No,
            QMessageBox::No);

        if (ret != QMessageBox::Yes) return;

        sm_st.CalibrationOfs(SERVO_IDS[idx]);
        statusLbl->setText(QString("Servo ID %1 zeroed").arg(SERVO_IDS[idx]));
    }

private:
    // ── Write one servo to a target position ────
    void writePosition(int idx, int pos) {
        u8  id[1] = { SERVO_IDS[idx] };
        s16 p[1]  = { (s16)pos };
        u16 s[1]  = { CMD_SPEED };
        u8  a[1]  = { CMD_ACC };
        sm_st.SyncWritePosEx(id, 1, p, s, a);
    }

    // ── Clean shutdown ──────────────────────────
    void shutdown() {
        if (!connected) return;
        timer->stop();
        sm_st.syncReadEnd();
        sm_st.end();
        connected = false;
    }

    // ── Members ─────────────────────────────────
    uint8_t rxPacket[4] = {};

    QSlider    *posSlider[NUM_SERVOS]{};
    QLabel     *posLabel [NUM_SERVOS]{};
    QLabel     *spdLabel [NUM_SERVOS]{};
    QPushButton *btnZero  [NUM_SERVOS]{};
    bool        userAdjusting[NUM_SERVOS] = {};

    QLineEdit   *portEdit;
    QPushButton *btnConnect;
    QPushButton *btnRelease;
    QPushButton *btnEnable;
    QLabel      *statusLbl;
    QTimer      *timer;
    bool connected = false;
};

#include "main.moc"

int main(int argc, char *argv[]) {
    QApplication app(argc, argv);
    ServoMonitor w;
    w.show();
    return app.exec();
}
