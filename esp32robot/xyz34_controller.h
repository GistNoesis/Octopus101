/**
 * xyz34_controller.h
 * ==================
 * The layer that turns a DESIRED xyz34 into joint angles.
 *
 * Dependency-free like setpoint_mover.h: no PS3, no servos, no Arduino API, no STL, no heap. The
 * solver is not compiled in -- it arrives as three function pointers, so this class holds the
 * STRATEGY and the platform supplies the arithmetic. On the ESP32 the hooks are
 * so101KinematicsInverse's ik_fk_tip_pos / ik_residual_norm / ik_solve_lm / ik_table_seed; the
 * desktop test binds the same four functions, so the strategy exercised on the desk is the strategy
 * on the arm.
 *
 * The strategy, which is the part worth testing:
 *
 *   1. measure the residual at the CURRENT pose. "Hold still" is a candidate like any other.
 *   2. attempt 1: Levenberg-Marquardt from the current pose.
 *   3. if that stalled above retryRes, attempt 2: LM from the nearest known pose in the seed
 *      table, over the request's cube and its 26 neighbours.
 *   4. accept only what strictly improves on step 1, otherwise hold the current pose.
 *
 * Step 4 is what makes the loop safe, and step 3 is why the fallback is the table and not the home
 * pose. A home start can converge to a pose far from where the arm is, so on consecutive ticks the
 * guard flips between two solutions and the arm oscillates between two joint positions -- the
 * symptom this replaced. A table start is the nearest KNOWN pose to the request, so it cannot move
 * the arm across the workspace.
 *
 * The solver only ever proposes. It never decides.
 */

#ifndef XYZ34_CONTROLLER_H
#define XYZ34_CONTROLLER_H

#include <math.h>

namespace ctrl {

/// The joint box the solver works in, its damping, and when to try the table.
struct CtlTune {
    float lo[5];        ///< joint soft limits, joints 0..4
    float hi[5];
    float lam;          ///< Levenberg-Marquardt damping
    float weight;       ///< weight on the wrist residual
    int   maxIter;      ///< iteration cap
    float tol;          ///< stop when the residual norm falls below this
    float retryRes;     ///< residual above which attempt 2 is launched
    float seedLam;      ///< wrist weight in the table lookup; 0 scores the tip alone
    bool  seedRetry;    ///< false reproduces the pre-table firmware: hold, never re-start
};

/// What the platform must supply. All five functions are plain C-callable and take float arrays.
struct SolverHooks {
    void (*fk)(const float q[5], float pos[3]);
    float (*residual)(const float q[5], const float tgt[3], const float ang[2], float weight);
    void (*lm)(const float q0[5], const float tgt[3], const float ang[2],
               float lam, float weight, int maxIter, float tol,
               const float lo[5], const float hi[5],
               float qOut[5], int* nIter, float* res);
    /// Nearest known pose to a request, searched over the request's cube and its 26 neighbours.
    /// Returns false when the request is outside the table or the block holds nothing.
    bool (*seed)(const float req[3], const float ang[2], float lam, float qOut[5]);

    /// Closed form for the projection of the fixed-jaw tip onto the wrist_roll axis. Null means
    /// "not available". When it is present it is the ONLY solver: an iterative method that fails
    /// tells you nothing about whether the request was reachable, and falling back to it turns an
    /// unreachable request into a slow drift instead of a refusal. See fixed_jaw_proj_ik.h.
    /// qCur is the measured pose: a point has several solutions and the one nearest it is chosen,
    /// so the arm does not jump to a mirror configuration it had no reason to take.
    bool (*proj)(const float tgt[3], const float ang[2], const float qCur[5], float qOut[5]);
};

/// What one tick did. Diagnostics, not control: nothing downstream may depend on these.
struct CtlDiag {
    float resInit;      ///< residual at the measured pose -- the bar to beat
    float resBest;      ///< residual of whatever was accepted
    float resSeed;      ///< residual of the table attempt, -1 when it did not run
    bool  accepted;     ///< the solve beat "hold still"
    bool  closedForm;   ///< the closed form was installed and found a solution
    bool  seedTried;    ///< attempt 2 ran
    bool  seedFound;    ///< the table returned a pose
    int   nIter;        ///< iterations used by attempt 1
    int   nSeedIter;    ///< iterations used by attempt 2
};

class Xyz34Controller {
public:
    void tune(const CtlTune& t) { tune_ = t; }
    const CtlTune& tune() const { return tune_; }
    void hooks(const SolverHooks& h) { hooks_ = h; }

    /// Solve toward `tgt` from the measured pose `qMeas`. Writes the commanded joints to qOut --
    /// which is simply qMeas when nothing improved, so the caller can always command qOut.
    /// Returns true when the solve was accepted.
    bool solve(const float qMeas[5], const float tgt[3], const float ang[2],
               float qOut[5], CtlDiag* diag) {
        for (int i = 0; i < 5; i++) qOut[i] = qMeas[i];
        CtlDiag d = {};
        d.resSeed = -1.0f;

        // 0. the closed form, when it is installed. No fallback: if it says there is no solution
        // inside the joint limits, that is the answer, and the caller's job is to not have asked.
        if (hooks_.proj) {
            float qProj[5];
            d.closedForm = hooks_.proj(tgt, ang, qMeas, qProj);
            if (d.closedForm) {
                for (int i = 0; i < 5; i++) qOut[i] = qProj[i];
                float res = hooks_.residual(qProj, tgt, ang, tune_.weight);
                d.resInit = hooks_.residual(qMeas, tgt, ang, tune_.weight);
                d.resBest = res;
                d.accepted = res < d.resInit;
                if (diag) *diag = d;
                return d.accepted;
            }
            d.resInit = hooks_.residual(qMeas, tgt, ang, tune_.weight);
            d.resBest = d.resInit;
            d.accepted = false;
            if (diag) *diag = d;
            return false;
        }

        // 1. the bar to beat: hold still. Kept apart from what the attempts leave behind, because
        // "the residual at the measured pose" and "the residual of the best attempt" are different
        // questions and the diagnostics must not confuse them.
        const float bar = hooks_.residual(qMeas, tgt, ang, tune_.weight);
        float best = bar;

        // 2. attempt 1: from the current pose.
        float res1 = 0.0f;
        attempt(qMeas, tgt, ang, qOut, d.nIter, &best, &res1);

        // 3. attempt 2: from the table, only if attempt 1 stalled.
        float res2 = -1.0f;
        if (tune_.seedRetry && best > tune_.retryRes && hooks_.seed) {
            float qSeed[5];
            d.seedTried = true;
            if (hooks_.seed(tgt, ang, tune_.seedLam, qSeed)) {
                d.seedFound = true;
                attempt(qSeed, tgt, ang, qOut, d.nSeedIter, &best, &res2);
            }
        }

        d.resInit = bar;
        d.resBest = best;
        d.resSeed = res2;
        d.accepted = best < bar;
        if (diag) *diag = d;
        return d.accepted;
    }

private:
    CtlTune tune_ = {};
    SolverHooks hooks_ = {};

    /// One LM attempt. Accepts only if it beats the running best, and records the residual either
    /// way so the caller can report what each start achieved.
    bool attempt(const float q0[5], const float tgt[3], const float ang[2],
                 float qOut[5], int& nIter, float* best, float* resOut) {
        float q[5];
        int n = 0;
        float res = 0.0f;
        hooks_.lm(q0, tgt, ang, tune_.lam, tune_.weight, tune_.maxIter, tune_.tol,
                  tune_.lo, tune_.hi, q, &n, &res);
        nIter = n;
        if (resOut) *resOut = res;
        if (res < *best) {
            for (int i = 0; i < 5; i++) qOut[i] = q[i];
            *best = res;
            return true;
        }
        return false;
    }
};

}  // namespace ctrl

#endif  // XYZ34_CONTROLLER_H