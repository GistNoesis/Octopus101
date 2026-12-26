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

// The three limits this panel reads and writes, and where they live.
// From REGISTER_REFERENCE.md: all three are two bytes, all three are read/write, and all three are saved in
// EEPROM -- "these values are saved even after power off. Torque must be disabled to write."  That last
// sentence is why the confirmation box says so: writing a limit with the servo holding itself is not a thing
// the servo is documented to do.
static constexpr int ANGLE_LIMIT_MAX = 4095;   // 0..4095, the encoder range
static constexpr int TORQUE_LIMIT_MAX = 1000;  // 0..1000 = 0..100% of maximum

enum LimitKind { LIMIT_MIN = 0, LIMIT_MAX = 1, LIMIT_TORQUE = 2 };

struct LimitInfo { const char* name; u8 addr; int maximum; };
static const LimitInfo LIMITS[3] = {
    { "Min Angle Limit", SMS_STS_MIN_ANGLE_LIMIT_L, ANGLE_LIMIT_MAX },
    { "Max Angle Limit", SMS_STS_MAX_ANGLE_LIMIT_L, ANGLE_LIMIT_MAX },
    { "Max Torque Limit", SMS_STS_MAX_TORQUE_L,     TORQUE_LIMIT_MAX },
};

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
        grid->addWidget(new QLabel("<b>Min Angle</b>"),                     0, 5);
        grid->addWidget(new QLabel("<b>Set</b>"),                           0, 6);
        grid->addWidget(new QLabel("<b>Max Angle</b>"),                     0, 7);
        grid->addWidget(new QLabel("<b>Set</b>"),                           0, 8);
        grid->addWidget(new QLabel("<b>Max Torque</b>"),                    0, 9);
        grid->addWidget(new QLabel("<b>Set</b>"),                           0, 10);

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

            for (int k = 0; k < 3; ++k) {
                limEdit[i][k] = new QLineEdit("--");
                limEdit[i][k]->setAlignment(Qt::AlignRight | Qt::AlignVCenter);
                limEdit[i][k]->setFixedWidth(56);
                limEdit[i][k]->setEnabled(false);
                grid->addWidget(limEdit[i][k], row, 5 + k * 2);

                btnLimSet[i][k] = new QPushButton("Set");
                btnLimSet[i][k]->setEnabled(false);
                grid->addWidget(btnLimSet[i][k], row, 6 + k * 2);

                int li = i, lk = k;
                connect(btnLimSet[i][k], &QPushButton::clicked,
                        this, [this, li, lk]() { doSetLimit(li, lk); });
            }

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
                for (int k = 0; k < 3; ++k) {
                    limEdit[i][k]->setEnabled(true);
                    btnLimSet[i][k]->setEnabled(true);
                }
            }
            readAllLimits();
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
    // ── Read the three limits of every servo ────
    // Done once at connect, and again after every write, because a write that the servo refuses is otherwise
    // invisible: the box would keep showing what was typed.
    void readAllLimits() {
        int missing = 0;
        for (int i = 0; i < NUM_SERVOS; ++i) {
            for (int k = 0; k < 3; ++k) {
                int v = sm_st.readWord(SERVO_IDS[i], LIMITS[k].addr);
                if (v < 0) {
                    limEdit[i][k]->setText("ERR");
                    limEdit[i][k]->setStyleSheet("color:#b00;");
                    ++missing;
                } else {
                    limEdit[i][k]->setText(QString::number(v));
                    limEdit[i][k]->setStyleSheet("");
                }
            }
        }
        if (missing)
            statusLbl->setText(QString("%1 limit read failed").arg(missing));
    }

    // ── Write one limit, then read it back ──────
    void doSetLimit(int idx, int kind) {
        if (!connected) return;
        const LimitInfo &L = LIMITS[kind];

        bool ok = false;
        int want = limEdit[idx][kind]->text().toInt(&ok);
        if (!ok || want < 0 || want > L.maximum) {
            QMessageBox::warning(this, L.name,
                QString("Enter a whole number between 0 and %1.")
                    .arg(L.maximum));
            return;
        }

        /* The confirmation says what the manual says about torque, because writing a limit with the servo
           holding its position is not a thing the manual documents. */
        int ret = QMessageBox::question(this, QString("Set %1").arg(L.name),
            QString("Servo ID %1 -- %2\n\n"
                    "Current: %3      New: %4\n\n"
                    "Written to EEPROM, so it survives power cycles.\n\n"
                    "The manual states torque must be DISABLED to write.  Release this servo first if the "
                    "write is refused.")
                .arg(SERVO_IDS[idx]).arg(L.name)
                .arg(limEdit[idx][kind]->text()).arg(want),
            QMessageBox::Yes | QMessageBox::No, QMessageBox::No);
        if (ret != QMessageBox::Yes) return;

        /* The 50 Hz position loop is stopped around the exchange.  A register read and a sync-read packet on
           the same wire, interleaved, are two replies for one request -- the read would answer to the wrong
           question. */
        timer->stop();
        sm_st.syncReadEnd();

        int ack = sm_st.writeWord(SERVO_IDS[idx], L.addr, (u16)want);

        sm_st.syncReadBegin(NUM_SERVOS, sizeof(rxPacket));
        timer->start(TICK_MS);

        if (!ack) {
            limEdit[idx][kind]->setText("ERR");
            statusLbl->setText(QString("Servo %1 refused the %2").arg(SERVO_IDS[idx]).arg(L.name));
            QMessageBox::critical(this, QString("Set %1").arg(L.name),
                QString("Servo ID %1 did not acknowledge the write.")
                    .arg(SERVO_IDS[idx]));
            return;
        }

        /* And then the read-back, which is the part that makes the box mean something. */
        int back = sm_st.readWord(SERVO_IDS[idx], L.addr);
        if (back < 0) {
            statusLbl->setText(QString("Servo %1 acknowledged, but the read-back failed")
                                   .arg(SERVO_IDS[idx]));
            QMessageBox::warning(this, QString("Set %1").arg(L.name),
                QString("Servo ID %1 acknowledged the write but did not answer the read-back.")
                    .arg(SERVO_IDS[idx]));
            return;
        }
        limEdit[idx][kind]->setText(QString::number(back));

        if (back == want) {
            statusLbl->setText(QString("Servo %1 %2 = %3, verified").arg(SERVO_IDS[idx]).arg(L.name).arg(back));
            QMessageBox::information(this, QString("Set %1").arg(L.name),
                QString("Servo ID %1: %2 is now %3 -- read back and confirmed.")
                    .arg(SERVO_IDS[idx]).arg(L.name).arg(back));
        } else {
            limEdit[idx][kind]->setStyleSheet("color:#b80;");
            statusLbl->setText(QString("Servo %1 reads %2, not %3").arg(SERVO_IDS[idx]).arg(back).arg(want));
            QMessageBox::warning(this, QString("Set %1").arg(L.name),
                QString("Servo ID %1 accepted %2 but reads back %3.\n\n"
                        "The value in EEPROM is not the value that was sent.")
                    .arg(SERVO_IDS[idx]).arg(want).arg(back));
        }
    }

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
    QLineEdit   *limEdit  [NUM_SERVOS][3]{};   /* min angle, max angle, max torque */
    QPushButton *btnLimSet[NUM_SERVOS][3]{};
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
