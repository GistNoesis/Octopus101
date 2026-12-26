// teleop.cpp
//
// Multi-arm teleop controller — each arm has its own serial port.
//
// Build:  cmake -B build && cmake --build build
//
// Usage:
//   ./teleop -p /dev/ttyACM0:input -p /dev/ttyACM1
//   ./teleop -p /dev/ttyACM0
//   ./teleop 3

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
#include <QCheckBox>
#include <QComboBox>
#include <QGroupBox>
#include <QScrollArea>
#include <QCommandLineParser>
#include <cstdint>
#include <memory>
#include <vector>
#include <string>
#include <iostream>
#include <algorithm>

#include <scservo/SCServo.h>

// ──────────────────────────────────────────────────
//  Constants
// ──────────────────────────────────────────────────
static constexpr int  NUM_SERVOS     = 6;
static constexpr int  MAX_ARMS       = 8;
static constexpr int  TICK_MS        = 20;
static constexpr int  POS_MIN        = 0;
static constexpr int  POS_MAX        = 4095;
static constexpr u16  CMD_SPEED      = 2400;
static constexpr u16  MAX_SPEED      = 3400;
static constexpr u8   CMD_ACC        = 50;
static constexpr int  DEFAULT_BAUD   = 1000000;
static constexpr int  HOME_POS       = 2048;   // center of 0–4095
static constexpr u8   SVID[6]        = {1,2,3,4,5,6};

// ──────────────────────────────────────────────────
//  Per-arm state
// ──────────────────────────────────────────────────
struct ArmState {
    std::unique_ptr<SMS_STS> servo;
    int         baud       = DEFAULT_BAUD;
    bool        connected  = false;
    bool        isInput    = false;
    int         followIdx  = -1;
    bool        motorsOn   = false;
    bool        speedLimit = true;    // true = bounded speed, false = max speed
    bool        adjusting  [NUM_SERVOS] = {};
    int16_t     lastPos    [NUM_SERVOS] = {};  // for speed calculation
    uint8_t     rxPacket   [4] = {};

    QLineEdit  *portEdit    = nullptr;
    QPushButton*btnConnect  = nullptr;
    QLabel     *armStatus   = nullptr;
    QCheckBox  *chkInput    = nullptr;
    QCheckBox  *chkSpeedLim = nullptr;
    QComboBox  *cmbFollow   = nullptr;
    QPushButton*btnMotors   = nullptr;
    QPushButton*btnHome     = nullptr;
    QSlider    *sliders     [NUM_SERVOS] = {};
    QLabel     *posLabels   [NUM_SERVOS] = {};
    QLabel     *spdLabels   [NUM_SERVOS] = {};
    QPushButton*btnZero     [NUM_SERVOS] = {};
    QWidget    *group       = nullptr;

    uint8_t servoId(int i) const { return SVID[i]; }
};

// ──────────────────────────────────────────────────
//  Main window
// ──────────────────────────────────────────────────
class TeleOpWindow : public QWidget {
    Q_OBJECT

public:
    explicit TeleOpWindow() {
        setWindowTitle("Teleop — Multi-Arm Servo Controller");
        resize(960, 540);

        btnConnectAll    = new QPushButton("Connect All");
        btnDisconnectAll = new QPushButton("Disconnect All");
        btnAllOff        = new QPushButton("ALL MOTORS OFF");
        btnAllOff->setStyleSheet(
            "QPushButton{font-weight:bold;color:#fff;background:#b00;padding:4px 14px;} "
            "QPushButton:hover{background:#d22;}");
        btnAddArm = new QPushButton("＋ Add Arm");
        statusLbl = new QLabel("No arms");

        auto *top = new QHBoxLayout;
        top->addWidget(btnConnectAll);
        top->addWidget(btnDisconnectAll);
        top->addWidget(btnAllOff);
        top->addSpacing(12);
        top->addWidget(btnAddArm);
        top->addStretch();
        top->addWidget(statusLbl);

        scrollArea = new QScrollArea;
        scrollArea->setWidgetResizable(true);
        armsContainer = new QWidget;
        armsLayout = new QVBoxLayout(armsContainer);
        armsLayout->setSpacing(10);
        armsLayout->setContentsMargins(4, 4, 4, 4);
        scrollArea->setWidget(armsContainer);
        armsLayout->addStretch();

        auto *main = new QVBoxLayout(this);
        main->setContentsMargins(8, 8, 8, 8);
        main->addLayout(top);
        main->addWidget(scrollArea, 1);

        timer = new QTimer(this);
        connect(timer, &QTimer::timeout, this, &TeleOpWindow::tick);

        connect(btnConnectAll,    &QPushButton::clicked, this, &TeleOpWindow::connectAll);
        connect(btnDisconnectAll, &QPushButton::clicked, this, &TeleOpWindow::disconnectAll);
        connect(btnAllOff,        &QPushButton::clicked, this, &TeleOpWindow::allMotorsOff);
        connect(btnAddArm,        &QPushButton::clicked, this, [this]() {
            addArm("", false, DEFAULT_BAUD);
        });
    }

    ~TeleOpWindow() override {
        safeShutdown();
    }

    void createArm(const std::string &port, bool asInput, int baud) {
        addArm(port, asInput, baud);
    }

    int armCount() const { return (int)arms.size(); }

protected:
    void closeEvent(QCloseEvent *ev) override {
        safeShutdown();
        QWidget::closeEvent(ev);
    }

private slots:
    void connectAll() {
        int ok = 0, fail = 0;
        for (int i = 0; i < (int)arms.size(); ++i)
            connectArm(i) ? ++ok : ++fail;
        statusLbl->setText(QString("%1/%2 connected").arg(ok).arg((int)arms.size()));
    }

    void disconnectAll() {
        for (int i = 0; i < (int)arms.size(); ++i)
            disconnectArm(i);
        statusLbl->setText("All disconnected");
    }

    void allMotorsOff() {
        for (auto &a : arms) {
            if (!a.connected) continue;
            for (int s = 0; s < NUM_SERVOS; ++s)
                a.servo->EnableTorque(a.servoId(s), 0);
            a.motorsOn = false;
            a.btnMotors->setText("Motors Off");
        }
        statusLbl->setText("ALL MOTORS OFF");
    }

    // ── 50 Hz tick ──────────────────────────────
    void tick() {
        // 1) Read all connected arms
        for (auto &arm : arms) {
            if (!arm.connected) continue;

            u8 ids[NUM_SERVOS];
            for (int i = 0; i < NUM_SERVOS; ++i)
                ids[i] = arm.servoId(i);

            arm.servo->syncReadPacketTx(ids, (u8)NUM_SERVOS,
                                        SMS_STS_PRESENT_POSITION_L,
                                        (u8)sizeof(arm.rxPacket));
            for (int s = 0; s < NUM_SERVOS; ++s) {
                if (!arm.servo->syncReadPacketRx(arm.servoId(s), arm.rxPacket)) {
                    arm.posLabels[s]->setText("ERR");
                    arm.spdLabels[s]->setText("ERR");
                    continue;
                }
                int16_t pos = arm.servo->syncReadRxPacketToWrod(0);
                int16_t spd = arm.servo->syncReadRxPacketToWrod(2);
                if (!arm.adjusting[s])
                    arm.sliders[s]->setValue(pos);
                arm.posLabels[s]->setText(QString::number(pos));
                arm.spdLabels[s]->setText(QString::number(spd));

                // Track previous position for speed calc
                arm.lastPos[s] = pos;
            }
        }

        // 2) Teleop: drive followers from their input source
        for (int fi = 0; fi < (int)arms.size(); ++fi) {
            auto &f = arms[fi];
            if (f.isInput || !f.connected) continue;
            if (f.followIdx < 0 || f.followIdx >= (int)arms.size()) continue;

            auto &src = arms[f.followIdx];
            if (!src.isInput || !src.connected) continue;

            for (int s = 0; s < NUM_SERVOS; ++s) {
                int16_t targetPos = src.sliders[s]->value();

                // Compute speed based on input arm's velocity
                int16_t delta = targetPos - src.lastPos[s];
                int16_t velocity = delta * (1000 / TICK_MS);  // steps/s
                if (velocity >  MAX_SPEED) velocity =  MAX_SPEED;
                if (velocity < -MAX_SPEED) velocity = -MAX_SPEED;

                u16 useSpeed;
                if (src.speedLimit) {
                    // Bounded speed: follower lags smoothly
                    useSpeed = CMD_SPEED;
                } else {
                    // Position mode: use actual velocity (fast catch-up)
                    useSpeed = static_cast<u16>(std::abs(velocity));
                    if (useSpeed == 0) useSpeed = CMD_SPEED;
                }

                uint8_t id[1]  = { f.servoId(s) };
                s16     p[1]   = { targetPos };
                u16     spd[1] = { useSpeed };
                u8      acc[1] = { CMD_ACC };
                f.servo->SyncWritePosEx(id, 1, p, spd, acc);
            }
        }
    }

    // ── Per-arm signals ─────────────────────────
    void toggleArm(int idx) {
        if (arms[idx].connected) disconnectArm(idx);
        else                     connectArm(idx);
    }

    void toggleInput(int idx, bool on) {
        auto &a = arms[idx];
        a.isInput = on;
        if (a.connected) {
            for (int s = 0; s < NUM_SERVOS; ++s)
                a.servo->EnableTorque(a.servoId(s), on ? 0 : 1);
            a.motorsOn = !on;
            a.btnMotors->setText(a.motorsOn ? "Motors ON" : "Motors Off");
        }
        if (on && a.followIdx >= 0) {
            a.followIdx = -1;
            a.cmbFollow->setCurrentIndex(0);
        }
        if (a.chkSpeedLim)
            a.chkSpeedLim->setEnabled(on);
        refreshFollowCombos();
        refreshArmUI(idx);
    }

    void onFollowChanged(int idx, int ci) {
        if (ci <= 0) {
            arms[idx].followIdx = -1;
            return;
        }
        arms[idx].followIdx = arms[idx].cmbFollow->itemData(ci).toInt();
    }

    void armMotorsToggle(int idx) {
        auto &a = arms[idx];
        if (!a.connected) return;
        bool on = !a.motorsOn;
        for (int s = 0; s < NUM_SERVOS; ++s)
            a.servo->EnableTorque(a.servoId(s), on ? 1 : 0);
        a.motorsOn = on;
        a.btnMotors->setText(on ? "Motors ON" : "Motors Off");
    }

    // ── Go Home ─────────────────────────────────
    void goHome(int idx) {
        auto &a = arms[idx];
        if (!a.connected) return;

        timer->stop();
        int r = QMessageBox::question(this, "Go Home",
            QString("Move Arm %1 to home position (%2)?")
                .arg(idx).arg(HOME_POS),
            QMessageBox::Yes | QMessageBox::No, QMessageBox::No);
        timer->start(TICK_MS);

        if (r != QMessageBox::Yes) return;

        for (int s = 0; s < NUM_SERVOS; ++s) {
            uint8_t id[1]  = { a.servoId(s) };
            s16     p[1]   = { HOME_POS };
            u16     spd[1] = { CMD_SPEED };
            u8      acc[1] = { CMD_ACC };
            a.servo->SyncWritePosEx(id, 1, p, spd, acc);
        }
        statusLbl->setText(QString("Arm %1 → home").arg(idx));
    }

    // ── Set Zero ────────────────────────────────
    void doSetZero(int ai, int si) {
        auto &a = arms[ai];
        if (!a.connected) return;
        uint8_t sid = a.servoId(si);

        timer->stop();

        int r = QMessageBox::question(this, "Set Zero",
            QString("Calibrate Arm %1, Servo %2 to zero?\n"
                    "Current position → logical zero (EEPROM).")
                .arg(ai).arg((int)sid),
            QMessageBox::Yes | QMessageBox::No, QMessageBox::No);

        if (r == QMessageBox::Yes) {
            a.servo->syncReadEnd();
            a.servo->CalibrationOfs(sid);
            a.servo->syncReadBegin(NUM_SERVOS, sizeof(a.rxPacket));
        }

        timer->start(TICK_MS);
    }

    void sliderPressed(int ai, int s)  { arms[ai].adjusting[s] = true; }
    void sliderMoved  (int ai, int s, int pos) {
        arms[ai].adjusting[s] = true;
        auto &a = arms[ai];
        if (a.connected && !a.isInput) {
            uint8_t id[1]  = { a.servoId(s) };
            s16     p[1]   = { (s16)pos };
            u16     spd[1] = { CMD_SPEED };
            u8      acc[1] = { CMD_ACC };
            a.servo->SyncWritePosEx(id, 1, p, spd, acc);
        }
    }
    void sliderReleased(int ai, int s) { arms[ai].adjusting[s] = false; }

private:
    // ── Safe shutdown (idempotent) ──────────────
    void safeShutdown() {
        if (shutdownDone) return;
        shutdownDone = true;

        timer->stop();
        for (auto &a : arms) {
            if (!a.connected) continue;
            for (int s = 0; s < NUM_SERVOS; ++s)
                a.servo->EnableTorque(a.servoId(s), 0);
            a.servo->syncReadEnd();
            a.servo->end();
            a.connected = false;
        }
    }

    // ── Connect one arm ─────────────────────────
    bool connectArm(int idx) {
        auto &a = arms[idx];
        if (a.connected) return true;

        std::string port = a.portEdit->text().toStdString();
        if (port.empty()) {
            QMessageBox::warning(this, "No port",
                QString("Arm %1: enter a serial port.").arg(idx));
            return false;
        }
        if (!a.servo->begin(a.baud, port.c_str())) {
            QMessageBox::critical(this, "Serial error",
                QString("Cannot open %1\nsudo chmod 666 %1")
                    .arg(QString::fromStdString(port)));
            return false;
        }
        a.servo->syncReadBegin(NUM_SERVOS, sizeof(a.rxPacket));

        a.connected = true;
        a.btnConnect->setText("Disconnect");
        a.armStatus->setText("●");
        a.armStatus->setStyleSheet("color:#2a2;font:12pt;");
        a.portEdit->setEnabled(false);

        if (!a.isInput) {
            for (int s = 0; s < NUM_SERVOS; ++s)
                a.servo->EnableTorque(a.servoId(s), 1);
            a.motorsOn = true;
            a.btnMotors->setText("Motors ON");
        }

        refreshArmUI(idx);
        timer->start(TICK_MS);
        return true;
    }

    // ── Disconnect one arm ──────────────────────
    void disconnectArm(int idx) {
        auto &a = arms[idx];
        if (!a.connected) return;

        for (int s = 0; s < NUM_SERVOS; ++s)
            a.servo->EnableTorque(a.servoId(s), 0);
        a.servo->syncReadEnd();
        a.servo->end();

        a.connected = false;
        a.motorsOn  = false;
        a.btnConnect->setText("Connect");
        a.armStatus->setText("○");
        a.armStatus->setStyleSheet("color:#888;font:12pt;");
        a.portEdit->setEnabled(true);
        a.btnMotors->setText("Motors Off");
        refreshArmUI(idx);

        bool any = false;
        for (auto &x : arms) if (x.connected) { any = true; break; }
        if (!any) timer->stop();
    }

    // ── Add arm to UI ───────────────────────────
    void addArm(const std::string &port, bool asInput, int baud) {
        if ((int)arms.size() >= MAX_ARMS) {
            QMessageBox::warning(this, "Limit",
                QString::number(MAX_ARMS) + " arms max.");
            return;
        }
        int idx = (int)arms.size();

        // Remove trailing stretch
        while (armsLayout->count() > 0) {
            QLayoutItem *last = armsLayout->itemAt(armsLayout->count() - 1);
            if (last && last->spacerItem()) {
                armsLayout->takeAt(armsLayout->count() - 1);
                delete last;
            } else break;
        }

        ArmState a;
        a.servo = std::make_unique<SMS_STS>();
        a.baud  = baud;
        a.isInput = asInput;
        a.speedLimit = true;

        a.group = new QGroupBox(QString("Arm %1").arg(idx));
        auto *al = new QVBoxLayout(a.group);

        // Row 0: port + connect + status
        auto *r0 = new QHBoxLayout;
        r0->addWidget(new QLabel("Port:"));
        a.portEdit = new QLineEdit(
            port.empty() ? QString("/dev/ttyACM%1").arg(idx)
                         : QString::fromStdString(port));
        a.portEdit->setPlaceholderText("/dev/ttyACM0");
        a.portEdit->setFixedWidth(130);
        r0->addWidget(a.portEdit);
        a.btnConnect = new QPushButton("Connect");
        r0->addWidget(a.btnConnect);
        connect(a.btnConnect, &QPushButton::clicked,
                this, [this, idx]() { toggleArm(idx); });
        a.armStatus = new QLabel("○");
        a.armStatus->setStyleSheet("color:#888;font:12pt;");
        r0->addWidget(a.armStatus);
        r0->addStretch();
        al->addLayout(r0);

        // Row 1: input / speed-limit / follow / motors / home
        auto *r1 = new QHBoxLayout;
        a.chkInput = new QCheckBox("Use as Input");
        a.chkInput->setChecked(asInput);
        r1->addWidget(a.chkInput);
        connect(a.chkInput, &QCheckBox::toggled,
                this, [this, idx](bool on) { toggleInput(idx, on); });

        a.chkSpeedLim = new QCheckBox("Speed-limited");
        a.chkSpeedLim->setChecked(true);
        a.chkSpeedLim->setToolTip(
            "Checked:  follower uses bounded speed (lags smoothly)\n"
            "Unchecked: follower uses actual velocity (fast catch-up)");
        a.chkSpeedLim->setEnabled(asInput);
        r1->addWidget(a.chkSpeedLim);
        connect(a.chkSpeedLim, &QCheckBox::toggled,
                this, [this, idx](bool on) { arms[idx].speedLimit = on; });

        r1->addWidget(new QLabel("Follow:"));
        a.cmbFollow = new QComboBox;
        a.cmbFollow->addItem("— None —");
        a.cmbFollow->setEnabled(false);
        r1->addWidget(a.cmbFollow);
        connect(a.cmbFollow,
                QOverload<int>::of(&QComboBox::currentIndexChanged),
                this, [this, idx](int ci) { onFollowChanged(idx, ci); });

        a.btnMotors = new QPushButton("Motors Off");
        r1->addWidget(a.btnMotors);
        connect(a.btnMotors, &QPushButton::clicked,
                this, [this, idx]() { armMotorsToggle(idx); });

        a.btnHome = new QPushButton("Home");
        r1->addWidget(a.btnHome);
        connect(a.btnHome, &QPushButton::clicked,
                this, [this, idx]() { goHome(idx); });

        r1->addStretch();
        al->addLayout(r1);

        // Row 2+: servo grid
        auto *grid = new QGridLayout;
        grid->setSpacing(3);
        grid->addWidget(new QLabel("<b>#</b>"),        0, 0);
        grid->addWidget(new QLabel("<b>Position</b>"), 0, 1);
        grid->addWidget(new QLabel("<b>Pos</b>"),      0, 2);
        grid->addWidget(new QLabel("<b>Spd</b>"),      0, 3);
        grid->addWidget(new QLabel("<b>Zero</b>"),     0, 4);

        for (int s = 0; s < NUM_SERVOS; ++s) {
            int row = s + 1;
            grid->addWidget(new QLabel(QString::number(s + 1)), row, 0);

            a.sliders[s] = new QSlider(Qt::Horizontal);
            a.sliders[s]->setRange(POS_MIN, POS_MAX);
            a.sliders[s]->setEnabled(false);
            grid->addWidget(a.sliders[s], row, 1);

            a.posLabels[s] = new QLabel("—");
            a.posLabels[s]->setAlignment(Qt::AlignRight | Qt::AlignVCenter);
            a.posLabels[s]->setMinimumWidth(48);
            grid->addWidget(a.posLabels[s], row, 2);

            a.spdLabels[s] = new QLabel("—");
            a.spdLabels[s]->setAlignment(Qt::AlignRight | Qt::AlignVCenter);
            a.spdLabels[s]->setMinimumWidth(48);
            grid->addWidget(a.spdLabels[s], row, 3);

            a.btnZero[s] = new QPushButton("Zero");
            a.btnZero[s]->setEnabled(false);
            grid->addWidget(a.btnZero[s], row, 4);

            int ai = idx, si = s;
            connect(a.sliders[s], &QSlider::sliderPressed,
                    this, [this, ai, si]() { sliderPressed(ai, si); });
            connect(a.sliders[s], &QSlider::sliderMoved,
                    this, [this, ai, si](int p) { sliderMoved(ai, si, p); });
            connect(a.sliders[s], &QSlider::sliderReleased,
                    this, [this, ai, si]() { sliderReleased(ai, si); });
            connect(a.btnZero[s], &QPushButton::clicked,
                    this, [this, ai, si]() { doSetZero(ai, si); });
        }
        grid->setColumnStretch(1, 3);
        al->addLayout(grid);

        armsLayout->addWidget(a.group);
        armsLayout->addStretch();
        arms.push_back(std::move(a));

        refreshFollowCombos();
        refreshArmUI(idx);
    }

    void refreshFollowCombos() {
        for (int i = 0; i < (int)arms.size(); ++i) {
            auto &a = arms[i];
            a.cmbFollow->blockSignals(true);
            a.cmbFollow->clear();
            a.cmbFollow->addItem("— None —");
            for (int j = 0; j < (int)arms.size(); ++j) {
                if (j == i) continue;
                if (arms[j].isInput)
                    a.cmbFollow->addItem(QString("Arm %1").arg(j), j);
            }
            if (a.followIdx >= 0 && a.followIdx < (int)arms.size()) {
                int ci = a.cmbFollow->findData(a.followIdx);
                if (ci >= 0) a.cmbFollow->setCurrentIndex(ci);
                else a.followIdx = -1;
            }
            a.cmbFollow->setEnabled(a.connected && !a.isInput);
            a.cmbFollow->blockSignals(false);
        }
    }

    void refreshArmUI(int idx) {
        auto &a = arms[idx];
        bool en = a.connected && !a.isInput;
        for (int s = 0; s < NUM_SERVOS; ++s) {
            a.sliders[s]->setEnabled(en);
            a.btnZero[s]->setEnabled(a.connected);
        }
        a.cmbFollow->setEnabled(a.connected && !a.isInput);
        if (a.chkSpeedLim)
            a.chkSpeedLim->setEnabled(a.isInput);
    }

    // ── Members ─────────────────────────────────
    std::vector<ArmState> arms;
    bool shutdownDone = false;

    QScrollArea *scrollArea;
    QWidget     *armsContainer;
    QVBoxLayout *armsLayout;
    QPushButton *btnConnectAll;
    QPushButton *btnDisconnectAll;
    QPushButton *btnAllOff;
    QPushButton *btnAddArm;
    QLabel      *statusLbl;
    QTimer      *timer;
};

#include "teleop.moc"

// ──────────────────────────────────────────────────
//  main
// ──────────────────────────────────────────────────
int main(int argc, char *argv[]) {
    QApplication app(argc, argv);

    QCommandLineParser parser;
    parser.setApplicationDescription(
        "Multi-arm servo teleop controller.\n"
        "Each arm uses its own serial port (servo IDs 1-6).");

    parser.addPositionalArgument("arms", "Number of arms (default 2).");

    QCommandLineOption portOpt({"p", "port"},
        "Add an arm. Format: PORT or PORT:input", "PORT[:input]");
    QCommandLineOption armsOpt({"a", "arms"},
        "Create N arms on /dev/ttyACM0..N-1.", "N");
    QCommandLineOption baudOpt({"b", "baud"},
        "Baud rate.", "baud", "1000000");

    parser.addOption(portOpt);
    parser.addOption(armsOpt);
    parser.addOption(baudOpt);
    parser.addHelpOption();
    parser.process(app);

    if (parser.isSet("help")) {
        parser.showHelp();
        return 0;
    }

    int baud = parser.value(baudOpt).toInt();

    TeleOpWindow w;

    if (parser.isSet(portOpt)) {
        for (const auto &spec : parser.values(portOpt)) {
            QString s = spec;
            bool isInput = false;
            if (s.endsWith(":input")) { isInput = true; s.chop(7); }
            w.createArm(s.toStdString(), isInput, baud);
        }
    } else if (parser.isSet(armsOpt)) {
        int n = qBound(1, parser.value(armsOpt).toInt(), MAX_ARMS);
        for (int i = 0; i < n; ++i)
            w.createArm(QString("/dev/ttyACM%1").arg(i).toStdString(), false, baud);
    } else {
        int n = 2;
        if (!parser.positionalArguments().isEmpty()) {
            bool ok;
            n = parser.positionalArguments().first().toInt(&ok);
            if (!ok || n < 1) n = 2;
            n = qMin(n, MAX_ARMS);
        }
        for (int i = 0; i < n; ++i)
            w.createArm(QString("/dev/ttyACM%1").arg(i).toStdString(), false, baud);
    }

    w.show();
    return app.exec();
}
