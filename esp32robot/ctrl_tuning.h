/**
 * ctrl_tuning.h
 * =============
 * The tuning the two policy classes run with, in one place.
 *
 * It exists so the desktop test and the firmware cannot drift apart. The test includes this file
 * and tunes the classes exactly as the sketch does, so a trajectory replayed offline is replayed
 * with the robot's numbers. Change a value here and both change together.
 *
 * ctrl_tuning_check() reports whether these values still agree with the sketch's own constants. The
 * sketch keeps its original AxisTuning / LM constants for the modes that do not go through these
 * classes (direct joint control), so duplication is possible and the check is what makes it
 * detectable instead of silent. It returns a text describing every mismatch, or NULL.
 */

#ifndef CTRL_TUNING_H
#define CTRL_TUNING_H

#include <stdio.h>

#include "setpoint_mover.h"
#include "xyz34_controller.h"

namespace ctrl {

/// Joint soft limits, radians, joints 0..5 (5 is the gripper).
static const float TUNE_JLO[6] = {
    -1.91986f, -1.74533f, -1.69f, -1.65806f, -2.74385f, -0.17453f
};
static const float TUNE_JHI[6] = {
     1.91986f,  1.74533f,  1.69f,  1.65806f,  2.84121f,  1.74533f
};

static const float TUNE_MIN_FORCE = 0.05f;
static const float TUNE_MAX_FORCE = 1.50f;
static const float TUNE_SPHERE_R  = 0.5f;
static const float TUNE_STEP_R    = 0.1f;
static const float TUNE_POLAR_MIN = 0.13f;
static const float TUNE_POLAR_MAX = 0.7f;

// Levenberg-Marquardt and the retry rule.
static const float TUNE_LAM      = 1e-4f;
static const float TUNE_WEIGHT   = 0.01f;
static const int   TUNE_MAX_ITER = 10;
static const float TUNE_TOL      = 1e-6f;
static const float TUNE_RETRY_RES = 1e-3f;
/// Wrist weight in the table lookup, measured at 0.05 on the 383,292-request reference set.
static const float TUNE_SEED_LAM = 0.05f;

/// Cartesian mode tuning: stick moves the tip.
inline MoverTune tune_xyz() {
    MoverTune t = {};
    t.mode = MOVER_XYZ;
    const AxisTune stick = { 20.0f, 0.0001f, 128.0f, +1.0f };
    const AxisTune trig  = { 20.0f, 0.00005f, 255.0f, +1.0f };
    t.ax[0] = { 20.0f, 0.0001f,  128.0f, +1.0f };   // x
    t.ax[1] = { 20.0f, -0.0001f, 128.0f, +1.0f };   // y
    t.ax[2] = { 20.0f, 0.00005f, 255.0f, +1.0f };   // z (l1 - l2)
    t.ax[3] = { 20.0f, 0.0004f,  128.0f, +1.0f };   // a3 (ry)
    t.ax[4] = { 20.0f, 0.0004f,  128.0f, +1.0f };   // a4 (rx)
    t.grip  = trig;
    t.sphereR = TUNE_SPHERE_R;
    t.stepRadius = TUNE_STEP_R;
    t.minForce = TUNE_MIN_FORCE;
    t.maxForce = TUNE_MAX_FORCE;
    t.polarMin = TUNE_POLAR_MIN;
    t.polarMax = TUNE_POLAR_MAX;
    for (int i = 0; i < 6; i++) { t.jlo[i] = TUNE_JLO[i]; t.jhi[i] = TUNE_JHI[i]; }
    (void)stick;
    return t;
}

/// Polar mode tuning: stick moves azimuth, reach and height.
inline MoverTune tune_polar() {
    MoverTune t = tune_xyz();
    t.mode = MOVER_POLAR;
    t.pol[0] = { 20.0f, 0.0002f,  128.0f, -1.0f };  // theta (lx), inverted
    t.pol[1] = { 20.0f, 0.00005f, 128.0f, +1.0f };  // r (ly)
    t.pol[2] = { 20.0f, 0.00005f, 255.0f, +1.0f };  // z (l1 - l2)
    t.pol[3] = { 20.0f, 0.0004f,  128.0f, +1.0f };  // a3
    t.pol[4] = { 20.0f, 0.0004f,  128.0f, +1.0f };  // a4
    return t;
}

/// Solver tuning. The joint box is joints 0..4; the gripper is not part of the IK.
inline CtlTune tune_ctl() {
    CtlTune t = {};
    for (int i = 0; i < 5; i++) { t.lo[i] = TUNE_JLO[i]; t.hi[i] = TUNE_JHI[i]; }
    t.lam = TUNE_LAM;
    t.weight = TUNE_WEIGHT;
    t.maxIter = TUNE_MAX_ITER;
    t.tol = TUNE_TOL;
    t.retryRes = TUNE_RETRY_RES;
    t.seedLam = TUNE_SEED_LAM;
    t.seedRetry = true;
    return t;
}

/// Describe any disagreement between these values and the ones the sketch declares for itself.
/// Returns a static buffer, NULL when everything agrees. `sk` carries the sketch's own constants.
struct SketchConsts {
    float lam, weight, tol, retryRes, sphereR, stepRadius;
    float minForce, maxForce, polarMin, polarMax;
    int   maxIter;
    float xyzSpeed[5], xyzDeadband[5], polSpeed[5], polDeadband[5];
    float gripSpeed, gripDeadband;
};

inline const char* tune_check(const SketchConsts& sk) {
    static char buf[256];
    int n = 0;
    auto bad = [&](const char* who, const char* a, float x, float y) {
        if (n + 64 < (int)sizeof(buf))
            n += snprintf(buf + n, sizeof(buf) - (size_t)n, "%s %s %.6g vs %.6g; ", who, a, x, y);
    };
    bad("IK_LAM", "lam", sk.lam, TUNE_LAM);
    bad("IK_WEIGHT", "weight", sk.weight, TUNE_WEIGHT);
    bad("IK_TOL", "tol", sk.tol, TUNE_TOL);
    bad("IK_RETRY_RES", "retry", sk.retryRes, TUNE_RETRY_RES);
    bad("IK_SPHERE_R", "sphere", sk.sphereR, TUNE_SPHERE_R);
    bad("IK_STEP_RADIUS", "step", sk.stepRadius, TUNE_STEP_R);
    bad("MIN_FORCE", "minF", sk.minForce, TUNE_MIN_FORCE);
    bad("MAX_FORCE", "maxF", sk.maxForce, TUNE_MAX_FORCE);
    bad("IKTRZ_R_MIN", "pmin", sk.polarMin, TUNE_POLAR_MIN);
    bad("IKTRZ_R_MAX", "pmax", sk.polarMax, TUNE_POLAR_MAX);
    if (sk.maxIter != TUNE_MAX_ITER && n + 64 < (int)sizeof(buf))
        n += snprintf(buf + n, sizeof(buf) - (size_t)n, "IK_MAX_ITER %d vs %d; ", sk.maxIter, TUNE_MAX_ITER);
    for (int i = 0; i < 5; i++) {
        bad("IKXYZ speed", "ax", sk.xyzSpeed[i], tune_xyz().ax[i].speed);
        bad("IKTRZ speed", "pol", sk.polSpeed[i], tune_polar().pol[i].speed);
    }
    bad("grip speed", "grip", sk.gripSpeed, tune_xyz().grip.speed);
    buf[n] = '\0';
    return n == 0 ? NULL : buf;
}

}  // namespace ctrl

#endif  // CTRL_TUNING_H