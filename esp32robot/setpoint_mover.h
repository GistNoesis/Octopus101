/**
 * setpoint_mover.h
 * ================
 * The layer that moves the DESIRED position.
 *
 * Nothing here talks to the robot. No PS3, no servos, no Arduino API, no STL, no heap, no virtual
 * calls -- pure arithmetic on an accumulated setpoint. That is deliberate: the same file compiles
 * on the ESP32 and in the desktop test that replays the MuJoCo dataset trajectories through it, so
 * the behaviour measured on the desk is the behaviour on the arm.
 *
 * It owns exactly the state the sticks integrate:
 *   - the desired tip (x, y, z)                 in cartesian mode
 *   - the desired azimuth and reach (theta, r)  in polar mode
 *   - the desired wrist angles a3, a4
 *   - the desired gripper
 *
 * It does NOT know how to reach any of it. Turning a desired point into joint angles is
 * Xyz34Controller's job, and keeping the two apart is the point: the integrator can be swept,
 * replayed offline and reasoned about without a solver in the way, and the solver can be changed
 * without touching how the sticks move the target.
 *
 * Two rules carried over from the firmware and kept verbatim, because they are load-bearing:
 *   - a cartesian step that would leave the z >= 0 hemisphere is REJECTED, not reprojected. The
 *     other axes keep sliding, so lifting z against the wall freezes z while x and y continue.
 *   - the solver target is the desired point pulled back inside a sphere of IK_STEP_RADIUS around
 *     the MEASURED tip. Without it the integrator can wind away from where the arm actually is.
 */

#ifndef SETPOINT_MOVER_H
#define SETPOINT_MOVER_H

// The only include. Arduino.h already provides these on the ESP32, and the desktop test needs them.
#include <math.h>

namespace ctrl {

enum MoverMode {
    MOVER_XYZ = 1,   ///< stick moves the tip in cartesian x, y, z
    MOVER_POLAR = 2  ///< stick moves azimuth, reach and z
};

/// One axis mapping, as the firmware's AxisTuning.
struct AxisTune {
    float deadband;   ///< raw input deadband, in the same units the input arrives in
    float speed;      ///< output units per tick per unit of input
    float inputMax;   ///< full-scale input magnitude (sticks 127, triggers 255)
    float sign;       ///< direction flip
};

struct MoverTune {
    MoverMode mode;
    AxisTune ax[5];   ///< xyz mode:  0:x  1:y  2:z  3:a3  4:a4
    AxisTune pol[5];  ///< polar mode: 0:theta  1:r  2:z  3:a3  4:a4
    AxisTune grip;
    float sphereR;        ///< hemisphere radius the desired tip must stay inside
    float stepRadius;     ///< how far ahead of the measured tip the solver target may lead
    float minForce;       ///< rate-clamp half-range at zero input
    float maxForce;       ///< rate-clamp half-range at full input
    float polarMin;       ///< reach lower limit
    float polarMax;       ///< reach upper limit
    float jlo[6];         ///< joint soft limits, gripper included
    float jhi[6];
};

/// One tick of input, already deadbanded by the caller: the PS3 gives sticks centred on 0 in
/// [-127, 127] and triggers 0..255, and the deadband is a property of the axis, not of the pad.
struct MoverInput {
    float lx, ly, rx, ry;   ///< sticks
    float l1, l2;           ///< z up / down
    float r1, r2;           ///< gripper close / open
};

class SetpointMover {
public:
    void tune(const MoverTune& t) { tune_ = t; }

    /// The reachability oracle: true when the solver has a solution for this point at this wrist
    /// angle. Installed from the sketch. Left null the guard does nothing and the mover behaves
    /// exactly as it did before.
    void reachability(bool (*f)(const float tgt[3], float a3, float a4)) { reach_ = f; }
    const MoverTune& tune() const { return tune_; }

    /// Put the setpoint on the arm. Called on mode entry and by the X button: without it the
    /// integrator carries a target from the last session and the arm jumps the moment control
    /// resumes.
    void reset(const float q_meas[6], const float tip[3]) {
        des_[0] = tip[0]; des_[1] = tip[1]; des_[2] = tip[2];
        hardHemisphere();
        a3_ = q_meas[3];
        a4_ = q_meas[4];
        grip_ = q_meas[5];
        theta_ = atan2f(des_[1], des_[0]);
        r_ = sqrtf(des_[0] * des_[0] + des_[1] * des_[1]);
        for (int i = 0; i < 3; i++) good_[i] = des_[i];
        live_ = true;
    }

    bool live() const { return live_; }

    /// Advance the setpoint one tick. `q_meas` is six measured joints in rad (the gripper
    /// included) and `tip` is the FK of joints 0..4.
    void step(const MoverInput& in, const float q_meas[6], const float tip[3]) {
        (void)tip;
        const AxisTune* A = (tune_.mode == MOVER_POLAR) ? tune_.pol : tune_.ax;
        if (tune_.mode == MOVER_POLAR) step_polar(in, A, q_meas);
        else                           step_cartesian(in, A);
        // The wrist accumulates the same way in both modes, then gets the same rate clamp.
        a3_ = angle_clamp(a3_ + A[3].sign * A[3].speed * in.ry, q_meas[3], in.ry, A[3].inputMax, 3);
        a4_ = angle_clamp(a4_ + A[4].sign * A[4].speed * in.rx, q_meas[4], in.rx, A[4].inputMax, 4);
        step_grip(in, q_meas);
        enforceReachable();
    }

    /// The point to solve toward: the desired position pulled inside the step sphere around the
    /// measured tip. This is the only output the cartesian/polar distinction survives into.
    void target(const float tip[3], float out[3]) const {
        float d[3];
        if (tune_.mode == MOVER_POLAR) {
            d[0] = r_ * cosf(theta_);
            d[1] = r_ * sinf(theta_);
            d[2] = des_[2];
        } else {
            d[0] = des_[0]; d[1] = des_[1]; d[2] = des_[2];
        }
        float dx = d[0] - tip[0], dy = d[1] - tip[1], dz = d[2] - tip[2];
        float n = sqrtf(dx * dx + dy * dy + dz * dz);
        if (n > tune_.stepRadius) {
            if (n < 1e-9f) { dx = tune_.stepRadius; dy = 0.0f; dz = 0.0f; }
            else { float s = tune_.stepRadius / n; dx *= s; dy *= s; dz *= s; }
        }
        out[0] = tip[0] + dx; out[1] = tip[1] + dy; out[2] = tip[2] + dz;
    }

    /// The desired position must never be somewhere the solver has no answer for. When the sticks
    /// ask for somewhere unreachable, walk back from the last reachable point toward the request and
    /// keep the furthest point that still has a solution. The arm then stops at the boundary instead
    /// of winding up into a request it can never satisfy -- and because the desired position itself
    /// is corrected, reversing the sticks does not first have to unwind that request.
    ///
    /// Bisecting rather than rejecting is deliberate: a hard stop at the first unreachable tick
    /// feels like the arm locking up while the stick is still moving, and the request is kept
    /// anyway inside des_, so the operator cannot see where the limit is.
    void enforceReachable() {
        if (!reach_) return;                       ///< no oracle installed: nothing to enforce
        float cand[3] = { des_[0], des_[1], des_[2] };
        if (reach_(cand, a3_, a4_)) {
            for (int i = 0; i < 3; i++) good_[i] = cand[i];
            return;
        }
        float lo[3] = { good_[0], good_[1], good_[2] };   ///< known reachable
        for (int k = 0; k < REACH_BISECT; k++) {
            float mid[3];
            for (int i = 0; i < 3; i++) mid[i] = 0.5f * (lo[i] + cand[i]);
            if (reach_(mid, a3_, a4_)) { for (int i = 0; i < 3; i++) lo[i] = mid[i]; }
            else                       { for (int i = 0; i < 3; i++) cand[i] = mid[i]; }
        }
        for (int i = 0; i < 3; i++) { des_[i] = lo[i]; good_[i] = lo[i]; }
        // the polar coordinates describe the same point, so they have to follow it
        theta_ = atan2f(des_[1], des_[0]);
        r_ = sqrtf(des_[0] * des_[0] + des_[1] * des_[1]);
    }

    /// The setpoint before the step-sphere projection -- what the sticks are asking for, which is
    /// not always what the solver is asked for.
    const float* desired() const { return des_; }
    float a3() const { return a3_; }
    float a4() const { return a4_; }
    float grip() const { return grip_; }
    float theta() const { return theta_; }
    float r() const { return r_; }

private:
    MoverTune tune_ = {};
    float des_[3] = {0, 0, 0};
    float a3_ = 0, a4_ = 0, grip_ = 0, theta_ = 0, r_ = 0;
    /// How finely the boundary is found when the sticks ask for somewhere unreachable. Ten
    /// halvings resolve the last reachable point to about a thousandth of the original step, which
    /// is finer than the servo resolution and far cheaper than a solver run per tick.
    static constexpr int REACH_BISECT = 10;
    float good_[3] = {0, 0, 0};   ///< the last desired position that had a solution
    bool (*reach_)(const float tgt[3], float a3, float a4) = nullptr;
    bool  live_ = false;

    static float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

    bool hemisphere(float x, float y, float z) const {
        // z >= 0 and inside the sphere. A point on the wall counts as inside.
        if (z < 0.0f) return false;
        float n = sqrtf(x * x + y * y + z * z);
        return !(n > tune_.sphereR);
    }

    /// Pull the cartesian setpoint back into the hemisphere. Used on reset, so a measured pose
    /// that is somehow outside cannot seed an out-of-region setpoint.
    void hardHemisphere() {
        float n = sqrtf(des_[0] * des_[0] + des_[1] * des_[1] + des_[2] * des_[2]);
        if (des_[2] < 0.0f) des_[2] = 0.0f;
        n = sqrtf(des_[0] * des_[0] + des_[1] * des_[1] + des_[2] * des_[2]);
        if (n > tune_.sphereR && n > 1e-9f) {
            float s = tune_.sphereR / n;
            des_[0] *= s; des_[1] *= s; des_[2] *= s;
        }
    }

    void step_cartesian(const MoverInput& in, const AxisTune* A) {
        // One axis at a time, and a rejected axis is left alone rather than reprojected: lifting z
        // against the sphere wall freezes z while x and y keep sliding along it.
        float nx = des_[0] + A[0].sign * A[0].speed * in.lx;
        if (hemisphere(nx, des_[1], des_[2])) des_[0] = nx;
        float ny = des_[1] + A[1].sign * A[1].speed * in.ly;
        if (hemisphere(des_[0], ny, des_[2])) des_[1] = ny;
        float nz = des_[2] + A[2].sign * A[2].speed * (in.l1 - in.l2);
        if (hemisphere(des_[0], des_[1], nz)) des_[2] = nz;
    }

    void step_polar(const MoverInput& in, const AxisTune* A, const float q_meas[6]) {
        (void)q_meas;
        // Not named PI: Arduino.h #defines PI as a macro and a local of that name is a redefinition.
        const float kPi = 3.14159265358979323846f;
        // Azimuth, wrapped, and accepted only if the resulting point is still in the hemisphere.
        float nth = theta_ + A[0].sign * A[0].speed * in.lx;
        while (nth >  kPi) nth -= 2.0f * kPi;
        while (nth < -kPi) nth += 2.0f * kPi;
        if (hemisphere(r_ * cosf(nth), r_ * sinf(nth), des_[2])) theta_ = nth;
        // Reach. Stick forward decreases the commanded reach, as in the firmware.
        float nr = clampf(r_ - A[1].speed * in.ly, tune_.polarMin, tune_.polarMax);
        if (hemisphere(nr * cosf(theta_), nr * sinf(theta_), des_[2])) r_ = nr;
        // Height.
        float nz = des_[2] + A[2].sign * A[2].speed * (in.l1 - in.l2);
        if (hemisphere(r_ * cosf(theta_), r_ * sinf(theta_), nz)) des_[2] = nz;
        des_[0] = r_ * cosf(theta_);
        des_[1] = r_ * sinf(theta_);
    }

    /// Confine an accumulated desired angle to the measured angle +- a rate range that widens with
    /// the input, then to the joint's soft limits. This is the firmware's direct-mode clamp applied
    /// to an integrator, and it is what keeps a stuck wrist target from drifting.
    float angle_clamp(float want, float actual, float input, float inputMax, int j) {
        float mag = fabsf(input) / inputMax;
        float lim = tune_.minForce + (tune_.maxForce - tune_.minForce) * mag;
        float v = clampf(want, actual - lim, actual + lim);
        return clampf(v, tune_.jlo[j], tune_.jhi[j]);
    }

    void step_grip(const MoverInput& in, const float q_meas[6]) {
        const AxisTune& G = tune_.grip;
        float gi = in.r1 - in.r2;
        grip_ += G.speed * gi;
        float mag = fabsf(gi) / G.inputMax;
        float lim = tune_.minForce + (tune_.maxForce - tune_.minForce) * mag;
        grip_ = clampf(grip_, q_meas[5] - lim, q_meas[5] + lim);
        grip_ = clampf(grip_, tune_.jlo[5], tune_.jhi[5]);
    }
};

}  // namespace ctrl

#endif  // SETPOINT_MOVER_H