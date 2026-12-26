/**
 * so101KinematicsInverse.cpp
 * ==========================
 * SO-101 fixed-jaw-tip: FK, analytical Jacobian, LM IK solver.
 *
 * - No heap allocation (no new/malloc/vector).
 * - All storage on the stack.
 * - Portable: desktop (tests) and ESP32 (Arduino).
 *
 * Desktop:
 *   g++ -O2 -DIK_ENABLE_TESTS -o so101kin_inv so101KinematicsInverse.cpp -lm
 *   g++ -O2 -DIK_ENABLE_TESTS -DIK_USE_FLOAT -o so101kin_inv_f32 so101KinematicsInverse.cpp -lm
 *
 * ESP32: compiled by Arduino IDE (no IK_ENABLE_TESTS → no main()).
 */
 

#include "so101KinematicsInverse.h"
#include "fixed_jaw_proj_ik.h"

#include <cmath>
#include <cstring>

// ===========================================================================
//  Internal types (use REAL)
// ===========================================================================

struct Mat4 { REAL m[4][4]; };
struct Vec3 { REAL v[3]; };

// ===========================================================================
//  Matrix / vector helpers
// ===========================================================================

static Mat4 mat4_identity() {
    Mat4 T; memset(T.m, 0, sizeof(T.m));
    T.m[0][0] = T.m[1][1] = T.m[2][2] = T.m[3][3] = REAL(1.0);
    return T;
}

static Mat4 mat4_mul(const Mat4* A, const Mat4* B) {
    Mat4 C;
    for (int i = 0; i < 4; i++)
        for (int j = 0; j < 4; j++) {
            REAL s = REAL(0.0);
            for (int k = 0; k < 4; k++) s += A->m[i][k] * B->m[k][j];
            C.m[i][j] = s;
        }
    return C;
}

static Vec3 vec3_cross(const Vec3* a, const Vec3* b) {
    Vec3 c;
    c.v[0] = a->v[1]*b->v[2] - a->v[2]*b->v[1];
    c.v[1] = a->v[2]*b->v[0] - a->v[0]*b->v[2];
    c.v[2] = a->v[0]*b->v[1] - a->v[1]*b->v[0];
    return c;
}

static Vec3 vec3_sub(const Vec3* a, const Vec3* b) {
    Vec3 c;
    c.v[0] = a->v[0] - b->v[0];
    c.v[1] = a->v[1] - b->v[1];
    c.v[2] = a->v[2] - b->v[2];
    return c;
}

// ===========================================================================
//  Rotation helpers
// ===========================================================================

static void quat_to_rot3(const REAL q[4], REAL R[3][3]) {
    REAL w = q[0], x = q[1], y = q[2], z = q[3];
    REAL n = sqrt(w*w + x*x + y*y + z*z);
    if (n < REAL(1e-12)) n = REAL(1.0);
    w /= n; x /= n; y /= n; z /= n;
    R[0][0] = REAL(1.0) - REAL(2.0)*(y*y + z*z);
    R[0][1] =            REAL(2.0)*(x*y - w*z);
    R[0][2] =            REAL(2.0)*(x*z + w*y);
    R[1][0] =            REAL(2.0)*(x*y + w*z);
    R[1][1] = REAL(1.0) - REAL(2.0)*(x*x + z*z);
    R[1][2] =            REAL(2.0)*(y*z - w*x);
    R[2][0] =            REAL(2.0)*(x*z - w*y);
    R[2][1] =            REAL(2.0)*(y*z + w*x);
    R[2][2] = REAL(1.0) - REAL(2.0)*(x*x + y*y);
}

static void axis_angle_to_rot3(const REAL axis[3], REAL angle, REAL R[3][3]) {
    REAL n = sqrt(axis[0]*axis[0] + axis[1]*axis[1] + axis[2]*axis[2]);
    if (n < REAL(1e-12)) n = REAL(1.0);
    REAL a[3] = { axis[0]/n, axis[1]/n, axis[2]/n };
    REAL c = cos(angle), s = sin(angle), C = REAL(1.0) - c;
    REAL K[3][3] = {
        { REAL(0.0), -a[2],  a[1] },
        {  a[2],  REAL(0.0), -a[0] },
        { -a[1],  a[0],  REAL(0.0) }
    };
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++)
            R[i][j] = c*((REAL(i==j) ? REAL(1.0) : REAL(0.0))) + C*a[i]*a[j] + s*K[i][j];
}

static Mat4 make_T(const REAL pos[3], const REAL quat[4]) {
    Mat4 T = mat4_identity();
    REAL R[3][3];
    quat_to_rot3(quat, R);
    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 3; j++) T.m[i][j] = R[i][j];
        T.m[i][3] = pos[i];
    }
    return T;
}

static Mat4 joint_rot_4x4(const REAL axis[3], REAL angle) {
    Mat4 T = mat4_identity();
    REAL R[3][3];
    axis_angle_to_rot3(axis, angle, R);
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++) T.m[i][j] = R[i][j];
    return T;
}

// ===========================================================================
//  Kinematic constants
// ===========================================================================

struct LinkDef { REAL pos[3]; REAL quat[4]; REAL axis[3]; };
static const int N_JOINTS = 5;

static const LinkDef CHAIN[N_JOINTS] = {
    { { REAL(0.0388353),  REAL(0.0),  REAL(0.0624) }, { REAL(0.0), REAL(0.0), REAL(-1.0), REAL(0.0) }, { REAL(0), REAL(0), REAL(1) } },
    { { REAL(-0.0303992), REAL(-0.0182778), REAL(-0.0542) }, { REAL(1.0), REAL(-1.0), REAL(-1.0), REAL(-1.0) }, { REAL(0), REAL(0), REAL(1) } },
    { { REAL(-0.11257), REAL(-0.028), REAL(0.0) }, { REAL(1.0), REAL(0.0), REAL(0.0), REAL(1.0) }, { REAL(0), REAL(0), REAL(1) } },
    { { REAL(-0.1349), REAL(0.0052), REAL(0.0) }, { REAL(1.0), REAL(0.0), REAL(0.0), REAL(-1.0) }, { REAL(0), REAL(0), REAL(1) } },
    { { REAL(5.55112e-17), REAL(-0.0611), REAL(0.0181) }, { REAL(0.0172091), REAL(-0.0172091), REAL(0.706897), REAL(0.706897) }, { REAL(0), REAL(0), REAL(1) } },
};

static const REAL FIXED_TIP_POS[3] = { REAL(-0.0081), REAL(0.0), REAL(-0.101) };
static const REAL ID_Q[4]         = { REAL(1.0), REAL(0.0), REAL(0.0), REAL(0.0) };

// ===========================================================================
//  FK: fixed jaw tip position  (public)
// ===========================================================================

void ik_fk_tip_pos(const REAL q[5], REAL pos_out[3]) {
    Mat4 T = mat4_identity();
    for (int i = 0; i < N_JOINTS; i++) {
        Mat4 T_off   = make_T(CHAIN[i].pos, CHAIN[i].quat);
        Mat4 T_joint = joint_rot_4x4(CHAIN[i].axis, q[i]);
        Mat4 tmp     = mat4_mul(&T, &T_off);
        T = mat4_mul(&tmp, &T_joint);
    }
    Mat4 T_tip = make_T(FIXED_TIP_POS, ID_Q);
    T = mat4_mul(&T, &T_tip);
    pos_out[0] = T.m[0][3];
    pos_out[1] = T.m[1][3];
    pos_out[2] = T.m[2][3];
}

// ===========================================================================
//  Analytical position Jacobian (3×5)  (public)
// ===========================================================================

void ik_jacobian_pos(const REAL q[5], REAL J[3][5]) {
    REAL p_tip_arr[3];
    ik_fk_tip_pos(q, p_tip_arr);
    Vec3 p_tip; p_tip.v[0]=p_tip_arr[0]; p_tip.v[1]=p_tip_arr[1]; p_tip.v[2]=p_tip_arr[2];

    Mat4 L = mat4_identity();
    for (int j = 0; j < N_JOINTS; j++) {
        Mat4 T_off = make_T(CHAIN[j].pos, CHAIN[j].quat);
        L = mat4_mul(&L, &T_off);

        Vec3 p_joint;
        p_joint.v[0] = L.m[0][3]; p_joint.v[1] = L.m[1][3]; p_joint.v[2] = L.m[2][3];

        Vec3 a_base;
        a_base.v[0] = L.m[0][0]*CHAIN[j].axis[0] + L.m[0][1]*CHAIN[j].axis[1] + L.m[0][2]*CHAIN[j].axis[2];
        a_base.v[1] = L.m[1][0]*CHAIN[j].axis[0] + L.m[1][1]*CHAIN[j].axis[1] + L.m[1][2]*CHAIN[j].axis[2];
        a_base.v[2] = L.m[2][0]*CHAIN[j].axis[0] + L.m[2][1]*CHAIN[j].axis[1] + L.m[2][2]*CHAIN[j].axis[2];

        Vec3 d = vec3_sub(&p_tip, &p_joint);
        Vec3 col = vec3_cross(&a_base, &d);
        J[0][j] = col.v[0]; J[1][j] = col.v[1]; J[2][j] = col.v[2];

        Mat4 T_rot = joint_rot_4x4(CHAIN[j].axis, q[j]);
        L = mat4_mul(&L, &T_rot);
    }
}

// ===========================================================================
//  Internal: full 5×5 Jacobian + residual
// ===========================================================================

static void full_jacobian(const REAL q[5], REAL weight, REAL J[5][5]) {
    REAL Jpos[3][5];
    ik_jacobian_pos(q, Jpos);
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 5; j++)
            J[i][j] = Jpos[i][j];
    REAL W = sqrt(weight);
    for (int j = 0; j < 5; j++) { J[3][j] = REAL(0.0); J[4][j] = REAL(0.0); }
    J[3][3] = W;
    J[4][4] = W;
}

static void compute_residual(const REAL q[5], const REAL target_pos[3],
                             const REAL target_ang[2], REAL weight, REAL r[5]) {
    REAL pos[3];
    ik_fk_tip_pos(q, pos);
    r[0] = pos[0] - target_pos[0];
    r[1] = pos[1] - target_pos[1];
    r[2] = pos[2] - target_pos[2];
    REAL W = sqrt(weight);
    r[3] = W * (q[3] - target_ang[0]);
    r[4] = W * (q[4] - target_ang[1]);
}

static REAL residual_norm(const REAL r[5]) {
    return sqrt(r[0]*r[0] + r[1]*r[1] + r[2]*r[2] + r[3]*r[3] + r[4]*r[4]);
}

// ===========================================================================
//  Gaussian elimination with partial pivoting – 5×5
// ===========================================================================

static int gauss_solve5(REAL A[5][5], REAL b[5], REAL x[5]) {
    for (int col = 0; col < 5; col++) {
        int piv = col;
        REAL piv_val = fabs(A[col][col]);
        for (int row = col + 1; row < 5; row++)
            if (fabs(A[row][col]) > piv_val) { piv_val = fabs(A[row][col]); piv = row; }
        if (piv_val < REAL(1e-15)) return -1;

        if (piv != col) {
            for (int j = col; j < 5; j++) { REAL t=A[col][j]; A[col][j]=A[piv][j]; A[piv][j]=t; }
            REAL tb = b[col]; b[col] = b[piv]; b[piv] = tb;
        }

        for (int row = col + 1; row < 5; row++) {
            REAL f = A[row][col] / A[col][col];
            for (int j = col; j < 5; j++) A[row][j] -= f * A[col][j];
            b[row] -= f * b[col];
        }
    }

    x[4] = b[4] / A[4][4];
    for (int i = 3; i >= 0; i--) {
        REAL s = b[i];
        for (int j = i + 1; j < 5; j++) s -= A[i][j] * x[j];
        x[i] = s / A[i][i];
    }
    return 0;
}

// ===========================================================================
//  LM solver  (public)
// ===========================================================================

void ik_solve_lm(const REAL q_init[5],
                 const REAL target_pos[3],
                 const REAL target_ang[2],
                 REAL lam, REAL weight, int max_iter, REAL tol,
                 const REAL lo[5], const REAL hi[5],
                 REAL q_out[5],
                 int* n_iter_out, REAL* res_out)
{
    REAL q[5];
    for (int i = 0; i < 5; i++) q[i] = q_init[i];

    int k = 0;
    for (k = 0; k < max_iter; k++) {
        REAL r[5];
        compute_residual(q, target_pos, target_ang, weight, r);
        if (residual_norm(r) < tol) break;

        REAL J[5][5];
        full_jacobian(q, weight, J);

        REAL JtJ[5][5];
        for (int i = 0; i < 5; i++)
            for (int j = 0; j < 5; j++) {
                REAL s = REAL(0.0);
                for (int k2 = 0; k2 < 5; k2++) s += J[k2][i] * J[k2][j];
                JtJ[i][j] = s;
            }

        for (int i = 0; i < 5; i++) JtJ[i][i] += lam;

        REAL rhs[5];
        for (int i = 0; i < 5; i++) {
            REAL s = REAL(0.0);
            for (int k2 = 0; k2 < 5; k2++) s += J[k2][i] * r[k2];
            rhs[i] = -s;
        }

        REAL dq[5];
        gauss_solve5(JtJ, rhs, dq);

        for (int i = 0; i < 5; i++) {
            q[i] += dq[i];
            if (q[i] < lo[i]) q[i] = lo[i];
            if (q[i] > hi[i]) q[i] = hi[i];
        }
    }

    for (int i = 0; i < 5; i++) q_out[i] = q[i];
    *n_iter_out = k;

    REAL rf[5];
    compute_residual(q, target_pos, target_ang, weight, rf);
    *res_out = residual_norm(rf);
}

// ===========================================================================
//  Tests (desktop only)
// ===========================================================================

#ifdef IK_ENABLE_TESTS

static const REAL TEST_TOL = IK_USE_FLOAT ? REAL(1e-4) : REAL(1e-10);

#include <cstdio>
#include <cstdlib>

// ── Jacobian test ──────────────────────────────────────────────────────────
static int test_jacobian() {
    const char* path = "so101_jacobian_ground_truth.csv";
    FILE* f = fopen(path, "r");
    if (!f) { fprintf(stderr, "Cannot open %s\n", path); return 1; }

    printf("=== Jacobian test ===\n");
    char line[2048];
    int n_rows = 0, n_fail = 0;
    double worst = 0.0;

    while (fgets(line, sizeof(line), f)) {
        if (line[0] == '#' || line[0] == '\n' || line[0] == '\r') continue;
        double v[20];
        int n = 0; char* p = line;
        while (n < 20) {
            char* end; v[n] = strtod(p, &end);
            if (end == p) break; p = end; n++;
            if (*p == ',') p++; else break;
        }
        if (n < 20) continue;

        REAL q[5]; for (int i = 0; i < 5; i++) q[i] = (REAL)v[i];
        REAL J[3][5];
        ik_jacobian_pos(q, J);

        double max_err = 0.0;
        for (int i = 0; i < 3; i++)
            for (int j = 0; j < 5; j++) {
                double diff = fabs((double)J[i][j] - v[5 + i*5 + j]);
                if (diff > max_err) max_err = diff;
            }
        if (max_err > worst) worst = max_err;
        int ok = (max_err < TEST_TOL);
        if (!ok) n_fail++;
        n_rows++;
        printf("  row %2d | max_J_err = %.6e | %s\n", n_rows, max_err, ok?"OK":"FAIL");
    }
    fclose(f);
    printf("  Rows: %d  Fails: %d  Worst: %.6e\n", n_rows, n_fail, worst);
    printf("  %s\n\n", n_fail == 0 ? "PASS" : "FAIL");
    return n_fail;
}

// ── LM test ────────────────────────────────────────────────────────────────
#define LM_MAX_HIST 101

static void lm_solve_hist(const REAL q_init[5], const REAL target_pos[3],
                          const REAL target_ang[2],
                          REAL lam, REAL weight, int max_iter, REAL tol,
                          const REAL lo[5], const REAL hi[5],
                          REAL q_out[5], int* n_iter_out, REAL* res_out,
                          REAL hist_q[LM_MAX_HIST][5], REAL hist_r[LM_MAX_HIST],
                          int* n_hist_out)
{
    REAL q[5]; for (int i = 0; i < 5; i++) q[i] = q_init[i];
    int n_hist = 0;

    for (int k = 0; k <= max_iter; k++) {
        REAL r[5];
        compute_residual(q, target_pos, target_ang, weight, r);
        REAL rn = residual_norm(r);

        if (n_hist < LM_MAX_HIST) {
            for (int i = 0; i < 5; i++) hist_q[n_hist][i] = q[i];
            hist_r[n_hist] = rn;
            n_hist++;
        }
        if (rn < tol) break;

        REAL J[5][5];
        full_jacobian(q, weight, J);

        REAL JtJ[5][5];
        for (int i = 0; i < 5; i++)
            for (int j = 0; j < 5; j++) {
                REAL s = REAL(0.0);
                for (int k2 = 0; k2 < 5; k2++) s += J[k2][i] * J[k2][j];
                JtJ[i][j] = s;
            }
        for (int i = 0; i < 5; i++) JtJ[i][i] += lam;

        REAL rhs[5];
        for (int i = 0; i < 5; i++) {
            REAL s = REAL(0.0);
            for (int k2 = 0; k2 < 5; k2++) s += J[k2][i] * r[k2];
            rhs[i] = -s;
        }

        REAL dq[5];
        gauss_solve5(JtJ, rhs, dq);

        for (int i = 0; i < 5; i++) {
            q[i] += dq[i];
            if (q[i] < lo[i]) q[i] = lo[i];
            if (q[i] > hi[i]) q[i] = hi[i];
        }
    }

    for (int i = 0; i < 5; i++) q_out[i] = q[i];
    *n_iter_out = n_hist - 1;
    *n_hist_out = n_hist;
    REAL rf[5];
    compute_residual(q, target_pos, target_ang, weight, rf);
    *res_out = residual_norm(rf);
}

static int test_lm() {
    const char* path = "so101_lm_ground_truth.csv";
    FILE* f = fopen(path, "r");
    if (!f) { fprintf(stderr, "Cannot open %s\n", path); return 1; }

    printf("=== LM fixed-λ solver test ===\n");
    char line[4096];
    int n_configs = 0, n_fail = 0;
    double worst_q_err = 0.0, worst_r_err = 0.0, worst_sol_err = 0.0;

    while (fgets(line, sizeof(line), f)) {
        if (line[0] == '#' || line[0] == '\n' || line[0] == '\r') continue;

        int nvals = 0;
        { char* p = line; while (*p) { if (*p == ',') nvals++; p++; } nvals++; }
        if (nvals < 34) continue;

        double v[34];
        { char* p = line;
          for (int i = 0; i < 34; i++) { char* end; v[i]=strtod(p,&end); p=end; if(*p==',')p++; }
        }

        REAL q_init[5], target_pos[3], target_ang[2], lo[5], hi[5];
        REAL lam, weight, tol;
        int max_iter, gt_n_iter;
        double gt_sol_q[5];

        for (int i = 0; i < 5; i++) q_init[i] = (REAL)v[i];
        for (int i = 0; i < 3; i++) target_pos[i] = (REAL)v[5+i];
        for (int i = 0; i < 2; i++) target_ang[i] = (REAL)v[8+i];
        lam = (REAL)v[10]; weight = (REAL)v[11];
        max_iter = (int)v[12]; tol = (REAL)v[13];
        for (int i = 0; i < 5; i++) lo[i] = (REAL)v[14+i];
        for (int i = 0; i < 5; i++) hi[i] = (REAL)v[19+i];
        gt_n_iter = (int)v[24];
        for (int i = 0; i < 5; i++) gt_sol_q[i] = v[26+i];

        // Float32: relax convergence tol (can't reach 1e-10 in 7 digits)
        REAL effective_tol = tol;
#ifdef IK_USE_FLOAT
        effective_tol = REAL(1e-6);
#endif

        REAL q_sol[5];
        int n_iter, n_hist;
        REAL res_norm;
        REAL hist_q[LM_MAX_HIST][5];
        REAL hist_r[LM_MAX_HIST];

        lm_solve_hist(q_init, target_pos, target_ang,
                      lam, weight, max_iter, effective_tol, lo, hi,
                      q_sol, &n_iter, &res_norm,
                      hist_q, hist_r, &n_hist);

#ifndef IK_USE_FLOAT
        // ── Double: full iterate-by-iterate verification ──
        int n_iterates_expected = gt_n_iter + 1;
        int lines_read = 0;
        double max_q_err = 0.0, max_r_err = 0.0;

        while (lines_read < n_iterates_expected && fgets(line, sizeof(line), f)) {
            if (line[0] == '#' || line[0] == '\n' || line[0] == '\r') continue;
            double iv[7];
            { char* p = line;
              for (int i = 0; i < 7; i++) { char* end; iv[i]=strtod(p,&end); p=end; if(*p==',')p++; }
            }
            int k = (int)iv[0];
            if (k < n_hist) {
                for (int i = 0; i < 5; i++) {
                    double d = fabs((double)hist_q[k][i] - iv[1+i]);
                    if (d > max_q_err) max_q_err = d;
                }
                double dr = fabs((double)hist_r[k] - iv[6]);
                if (dr > max_r_err) max_r_err = dr;
            }
            lines_read++;
        }

        if (lines_read < n_iterates_expected) {
            int rem = n_iterates_expected - lines_read;
            while (rem > 0 && fgets(line, sizeof(line), f)) {
                if (line[0] == '#' || line[0] == '\n') continue;
                rem--;
            }
        }

        double sol_err = 0.0;
        for (int i = 0; i < 5; i++) {
            double d = fabs((double)q_sol[i] - gt_sol_q[i]);
            if (d > sol_err) sol_err = d;
        }

        int ok = (max_q_err < TEST_TOL) && (max_r_err < TEST_TOL) &&
                 (sol_err < TEST_TOL) && (n_iter == gt_n_iter);
        if (!ok) n_fail++;
        if (max_q_err > worst_q_err) worst_q_err = max_q_err;
        if (max_r_err > worst_r_err) worst_r_err = max_r_err;
        if (sol_err > worst_sol_err) worst_sol_err = sol_err;

        printf("  cfg %2d | n_iter=%2d (gt=%2d) | q_err=%.3e | r_err=%.3e | sol_err=%.3e | %s\n",
               n_configs+1, n_iter, gt_n_iter, max_q_err, max_r_err, sol_err, ok?"OK":"FAIL");

#else
        // ── Float: drain iterate lines, check final solution only ──
        int lines_to_skip = gt_n_iter + 1;
        while (lines_to_skip > 0 && fgets(line, sizeof(line), f)) {
            if (line[0] == '#' || line[0] == '\n') continue;
            lines_to_skip--;
        }

        double sol_err = 0.0;
        for (int i = 0; i < 5; i++) {
            double d = fabs((double)q_sol[i] - gt_sol_q[i]);
            if (d > sol_err) sol_err = d;
        }
        double max_q_err = sol_err;
        double max_r_err = (double)res_norm;

        int ok = (sol_err < TEST_TOL) && ((double)res_norm < TEST_TOL);
        if (!ok) n_fail++;
        if (max_q_err > worst_q_err) worst_q_err = max_q_err;
        if (max_r_err > worst_r_err) worst_r_err = max_r_err;
        if (sol_err > worst_sol_err) worst_sol_err = sol_err;

        printf("  cfg %2d | n_iter=%2d | res=%.3e | sol_err=%.3e | %s\n",
               n_configs+1, n_iter, (double)res_norm, sol_err, ok?"OK":"FAIL");
#endif
        n_configs++;
    }

    fclose(f);
    printf("\n  Configs: %d  Fails: %d\n", n_configs, n_fail);
    printf("  Worst q_err   = %.3e\n", worst_q_err);
    printf("  Worst r_err   = %.3e\n", worst_r_err);
    printf("  Worst sol_err = %.3e\n", worst_sol_err);
    printf("  %s\n\n", n_fail == 0 ? "ALL PASS" : "FAIL");
    return n_fail;
}

// ── main ───────────────────────────────────────────────────────────────────
int main(int argc, char* argv[]) {
    int do_jac = 1, do_lm = 1;
    if (argc > 1) {
        if (strcmp(argv[1], "jacobian") == 0) { do_jac=1; do_lm=0; }
        else if (strcmp(argv[1], "lm") == 0)   { do_jac=0; do_lm=1; }
    }
    int fails = 0;
    if (do_jac) fails += test_jacobian();
    if (do_lm)  fails += test_lm();
    printf("=== Overall: %s ===\n", fails == 0 ? "PASS" : "FAIL");
    return fails;
}

#endif // IK_ENABLE_TESTS

// ===========================================================================
//  The compressed seed table lookup
// ===========================================================================
//
// The table itself is so101SeedTable.h, generated output -- see the header of that file for the
// command that produces it and for what the table is worth. What the lookup does here is find the
// pose in it nearest the request, over the request's cube and its 26 neighbours.
//
// What the table buys, measured on 383,292 requests built by forward kinematics:
//   home start only            36.58 % of position requests unreached
//   this table, own cube only   6.74 %
//   this table, + 27 cubes      5.18 %
// and for posed requests, where the wrist is part of the request, 15.80 % and 11.42 %.

#ifndef IK_NO_SEED_TABLE
#include "so101SeedTable.h"
#endif

namespace {

/// Decode one int16 stored against [lo, hi].
inline REAL iqz(short s, REAL lo, REAL hi) {
    return lo + ((REAL)s + REAL(32768)) * (hi - lo) / REAL(65535);
}

/// Fold an angle difference into (-pi, pi]. Without this a pose that differs from the request by
/// one full turn scores as six radians of wrist error, and a good start is thrown away.
inline REAL iwrap(REAL a) {
    const REAL T = REAL(6.283185307179586);
    while (a >  T * REAL(0.5)) a -= T;
    while (a < -T * REAL(0.5)) a += T;
    return a;
}

}  // namespace

#ifdef IK_NO_SEED_TABLE
/* No table, no lookup.  Answering false is the whole contract: the caller keeps whichever residual
   it already has and never re-starts, exactly as the firmware did before the table existed.
   Returning a pose from here would be worse than returning nothing. */
bool ik_table_seed(const REAL req[3], const REAL ang[2], REAL lam, REAL q_out[5]) {
    (void)req; (void)ang; (void)lam; (void)q_out;
    return false;
}
#else
bool ik_table_seed(const REAL req[3], const REAL ang[2], REAL lam, REAL q_out[5]) {
    // Which cube the request lands in. Out of range means the request is outside the measured
    // box, and answering with the first pose in the table would silently hand back a pose that is
    // nowhere near the request -- the failure mode the home fallback used to have.
    const REAL cell = REAL(IKT_CELL);
    int ix = (int)std::floor((req[0] - REAL(IKT_O[0])) / cell);
    int iy = (int)std::floor((req[1] - REAL(IKT_O[1])) / cell);
    int iz = (int)std::floor((req[2] - REAL(IKT_O[2])) / cell);
    if (ix < 0 || ix >= IKT_NX || iy < 0 || iy >= IKT_NY || iz < 0 || iz >= IKT_NZ) return false;

    int best = -1;
    REAL bd = REAL(0);
    // The request's own cube plus its 26 neighbours. A block that happens to hold nothing simply
    // scores no candidate and best stays -1.
    for (int dz = -1; dz <= 1; dz++) {
        int kz = iz + dz;
        if (kz < 0 || kz >= IKT_NZ) continue;
        for (int dy = -1; dy <= 1; dy++) {
            int ky = iy + dy;
            if (ky < 0 || ky >= IKT_NY) continue;
            for (int dx = -1; dx <= 1; dx++) {
                int kx = ix + dx;
                if (kx < 0 || kx >= IKT_NX) continue;
                const int ci = (kz * IKT_NY + ky) * IKT_NX + kx;
                for (long t = IKT_OFF[ci]; t < (long)IKT_OFF[ci + 1]; t++) {
                    const short* p = IKT_POSE + (long)t * (IKT_NJ + 3);
                    REAL ex = iqz(p[IKT_NJ + 0], REAL(IKT_BLO[0]), REAL(IKT_BHI[0])) - req[0];
                    REAL ey = iqz(p[IKT_NJ + 1], REAL(IKT_BLO[1]), REAL(IKT_BHI[1])) - req[1];
                    REAL ez = iqz(p[IKT_NJ + 2], REAL(IKT_BLO[2]), REAL(IKT_BHI[2])) - req[2];
                    REAL d = ex * ex + ey * ey + ez * ez;
                    // Guarded, not merely multiplied by zero: with lam = 0 the caller has no
                    // angles to give, and reading ang[] under a zero weight is how a null pointer
                    // gets dereferenced on a position-only request.
                    if (lam != REAL(0)) {
                        REAL e3 = iwrap(iqz(p[3], REAL(IKT_JLO[3]), REAL(IKT_JHI[3])) - ang[0]);
                        REAL e4 = iwrap(iqz(p[4], REAL(IKT_JLO[4]), REAL(IKT_JHI[4])) - ang[1]);
                        d += lam * lam * (e3 * e3 + e4 * e4);
                    }
                    if (best < 0 || d < bd) { bd = d; best = (int)t; }
                }
            }
        }
    }
    if (best < 0) return false;
    const short* p = IKT_POSE + (long)best * (IKT_NJ + 3);
    for (int j = 0; j < IKT_NJ && j < 5; j++) q_out[j] = iqz(p[j], REAL(IKT_JLO[j]), REAL(IKT_JHI[j]));
    return true;
}
#endif /* IK_NO_SEED_TABLE */

// Residual norm of a candidate solution, weighted the same way the LM solver weights its
// residuals. This is the bar Xyz34Controller judges attempts against, so it lives with the solver
// and not with the sketch: the desktop test has to be able to call it.
float ik_residual_norm(const REAL q[5],
                       const REAL target_pos[3],
                       const REAL target_ang[2], float weight) {
    REAL p[3];
    ik_fk_tip_pos(q, p);
    REAL W  = (REAL)sqrtf(weight);
    REAL e0 = p[0] - target_pos[0];
    REAL e1 = p[1] - target_pos[1];
    REAL e2 = p[2] - target_pos[2];
    REAL e3 = W * (q[3] - target_ang[0]);
    REAL e4 = W * (q[4] - target_ang[1]);
    return sqrtf(e0*e0 + e1*e1 + e2*e2 + e3*e3 + e4*e4);
}

/* ═══════════════════════════════════════════════════════════════════════════
   Closed-form IK for the projection of the fixed-jaw tip onto the wrist_roll
   axis.  See fixed_jaw_proj_ik.h for why this is closed form and what was
   verified.  Every constant below is derived from CHAIN at start-up; none of
   them is written down as a number.
   ═══════════════════════════════════════════════════════════════════════════ */

ProjIKGeom projIK = { 0,0, 0,0, 0,0, 0,0, 0 };

/* The frame at joint i's own axis, BEFORE joint i rotates:
   T_0..T_{i-1} with each joint's rotation applied, times make_T(pos_i, quat_i). */
static Mat4 proj_joint_frame(int i, const REAL q[5]) {
    Mat4 T = mat4_identity();
    for (int k = 0; k <= i; k++) {
        Mat4 T_off = make_T(CHAIN[k].pos, CHAIN[k].quat);
        T = mat4_mul(&T, &T_off);
        if (k == i) break;                    /* stop before this joint turns */
        Mat4 T_joint = joint_rot_4x4(CHAIN[k].axis, q[k]);
        T = mat4_mul(&T, &T_joint);
    }
    return T;
}

/* World position of joint i's axis origin. */
static void proj_joint_origin(int i, const REAL q[5], REAL out[3]) {
    Mat4 F = proj_joint_frame(i, q);
    out[0] = F.m[0][3]; out[1] = F.m[1][3]; out[2] = F.m[2][3];
}

/* World direction of joint i's axis.  Independent of q_i: rotating about an axis
   cannot change the axis. */
static void proj_joint_axis(int i, const REAL q[5], REAL out[3]) {
    Mat4 F = proj_joint_frame(i, q);
    const REAL* a = CHAIN[i].axis;
    out[0] = F.m[0][0]*a[0] + F.m[0][1]*a[1] + F.m[0][2]*a[2];
    out[1] = F.m[1][0]*a[0] + F.m[1][1]*a[1] + F.m[1][2]*a[2];
    out[2] = F.m[2][0]*a[0] + F.m[2][1]*a[1] + F.m[2][2]*a[2];
}

/* Fold an angle into (-pi, pi].  q0 is only defined modulo a full turn, and the joint limits are a
   window of +-1.92 rad inside it -- so an angle that is really near zero can come out of the formula
   as 2*pi and look, wrongly, like it is out of range.  Behind the robot at azimuth near -pi that is
   exactly what happens: the far branch gives pi - phi ~ 2pi, which the box check rejects, and with
   the near branch also out of range at +-pi the point is reported unreachable when it is not. */
static REAL wrapPi(REAL a) {
    const REAL two = REAL(2) * REAL(M_PI);
    while (a >  REAL(M_PI)) a -= two;
    while (a < -REAL(M_PI)) a += two;
    return a;
}

void proj_ik_init(void) {
    /* Reference pose: every pitch joint at zero, and q4 irrelevant because the
       projection point does not depend on it. */
    REAL q[5] = { REAL(0), REAL(0), REAL(0), REAL(0), REAL(0) };
    REAL base[3], p[3][4], Q[3], u[3];

    proj_joint_origin(0, q, base);            /* the vertical axis passes here */
    for (int i = 1; i <= 3; i++) proj_joint_origin(i, q, p[i-1]);

    /* The projection point: a point on the wrist_roll axis, at the parameter that
       the tip's own offset contributes.  s = tip . axis, which is invariant under
       the roll because the roll turns only the tip's x and y. */
    proj_joint_origin(4, q, Q);               /* start on the axis */
    proj_joint_axis(4, q, u);
    REAL s = FIXED_TIP_POS[0]*CHAIN[4].axis[0]
           + FIXED_TIP_POS[1]*CHAIN[4].axis[1]
           + FIXED_TIP_POS[2]*CHAIN[4].axis[2];
    Q[0] += s*u[0]; Q[1] += s*u[1]; Q[2] += s*u[2];

    /* Planar coordinates: undo q0 (zero here) and drop the out-of-plane part. */
    projIK.yoff = Q[1] - base[1];
    /* Horizontal: measured from the vertical axis, which is what rho is measured
       from.  Vertical: absolute, because the target's z is absolute and mixing the
       two frames put a constant 62.4 mm into every solve. */
    projIK.ox = p[0][0] - base[0];  projIK.oz = p[0][2];
    projIK.ax = p[1][0] - p[0][0];  projIK.az = p[1][2] - p[0][2];
    projIK.bx = p[2][0] - p[1][0];  projIK.bz = p[2][2] - p[1][2];
    projIK.gx = Q[0]   - p[2][0];   projIK.gz = Q[2]   - p[2][2];
}

/* Every solution the closed form can produce, WITHOUT the joint-limit filter.
   This exists so a test can ask the question that matters: the pose a target was generated from is
   itself a solution, so if that pose is not in this list the formula is missing a branch -- and no
   amount of limit-filtering can hide that.  Returns the count; out may hold up to maxc. */
int proj_ik_candidates(REAL out[8][5], const REAL tgt[3], REAL ta3, REAL ta4, int maxc) {
    REAL zq[5] = { REAL(0), REAL(0), REAL(0), REAL(0), REAL(0) };
    REAL base[3];
    proj_joint_origin(0, zq, base);

    const REAL vx = tgt[0] - base[0];
    const REAL vy = tgt[1] - base[1];
    const REAL R  = sqrt(vx*vx + vy*vy);
    if (R < REAL(1e-9)) return 0;
    const REAL phi = atan2(vy, vx);
    const REAL sa = projIK.yoff / R;
    if (sa < REAL(-1) || sa > REAL(1)) return 0;

    int n = 0;
    for (int side = 1; side >= -1 && n < maxc; side -= 2) {
        const REAL q0 = wrapPi((side < 0) ? (REAL(M_PI) - asin(sa) - phi)
                                          : (asin(sa) - phi));
        const REAL rho = (REAL)side * sqrt(R*R - projIK.yoff*projIK.yoff);
        const REAL z   = tgt[2];

        const REAL Wx = rho - projIK.ox;
        const REAL Wz = z   - projIK.oz;

        const REAL c3 = cos(ta3), s3 = sin(ta3);
        const REAL Dx = projIK.bx + projIK.gx*c3 + projIK.gz*s3;
        const REAL Dz = projIK.bz - projIK.gx*s3 + projIK.gz*c3;

        const REAL Wn = Wx*Wx + Wz*Wz;
        const REAL An = projIK.ax*projIK.ax + projIK.az*projIK.az;
        const REAL Dn = Dx*Dx + Dz*Dz;
        if (An < REAL(1e-12) || Dn < REAL(1e-12)) continue;

        const REAL cv = (Wn - An - Dn) / (REAL(2) * sqrt(An) * sqrt(Dn));
        if (cv < REAL(-1) || cv > REAL(1)) continue;   /* this side cannot reach it */

        const REAL alpha = atan2(projIK.az, projIK.ax);
        const REAL delta = atan2(Dz, Dx);
        const REAL arm   = acos(cv);

        for (int br = 0; br < 2 && n < maxc; br++) {
            const REAL q2 = (br == 0) ? (delta - alpha + arm) : (delta - alpha - arm);
            const REAL c2 = cos(q2), s2 = sin(q2);
            const REAL Ex = projIK.ax + Dx*c2 + Dz*s2;
            const REAL Ez = projIK.az - Dx*s2 + Dz*c2;
            const REAL q1 = atan2(Ez, Ex) - atan2(Wz, Wx);
            REAL c[5] = { wrapPi(q0), wrapPi(q1), wrapPi(q2), ta3, ta4 };
            for (int i = 0; i < 5; i++) out[n][i] = c[i];
            n++;
        }
    }
    return n;
}

bool proj_ik_solve(REAL q[5], const REAL tgt[3], REAL ta3, REAL ta4,
                   const REAL lo[5], const REAL hi[5], const REAL qCur[5]) {
    REAL cand[8][5];
    int ncand = proj_ik_candidates(cand, tgt, ta3, ta4, 8);
    if (ncand == 0) return false;

    /* Keep only the candidates inside the joint limits, then take the one nearest the pose we are
       in.  Behind the robot the two q0 branches are mirror images, so the first that fits is
       frequently the mirror of where the arm actually is; and with several fitting, returning the
       first makes the arm jump to a configuration it had no reason to leave. */
    int best = -1;
    REAL bestD = REAL(1e30);
    for (int k = 0; k < ncand; k++) {
        bool inside = true;
        for (int i = 0; i < 5; i++) {
            if (cand[k][i] < lo[i] || cand[k][i] > hi[i]) { inside = false; break; }
        }
        if (!inside) continue;
        REAL d = REAL(0);
        for (int i = 0; i < 5; i++) d += fabs(cand[k][i] - qCur[i]);
        if (d < bestD) { bestD = d; best = k; }
    }
    if (best < 0) return false;
    for (int i = 0; i < 5; i++) q[i] = cand[best][i];
    return true;
}

/* Where the projection point is, for a pose.  The inverse of what the user is
   aiming at, and the only way to check the closed form without trusting it. */
void proj_ik_forward(const REAL q[5], REAL out[3]) {
    REAL origin[3], u[3];
    proj_joint_origin(4, q, origin);
    proj_joint_axis(4, q, u);
    REAL s = FIXED_TIP_POS[0]*CHAIN[4].axis[0]
           + FIXED_TIP_POS[1]*CHAIN[4].axis[1]
           + FIXED_TIP_POS[2]*CHAIN[4].axis[2];
    out[0] = origin[0] + s*u[0];
    out[1] = origin[1] + s*u[1];
    out[2] = origin[2] + s*u[2];
}
