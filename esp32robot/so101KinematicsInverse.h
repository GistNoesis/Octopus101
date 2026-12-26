/**
 * so101KinematicsInverse.h
 * ========================
 * Public API for the SO-101 fixed-jaw-tip IK solver.
 *
 * Compile-time options (via #define):
 *   IK_USE_FLOAT   – use 32-bit float (faster on ESP32)
 *   IK_ENABLE_TESTS – build the self-test main() (desktop only)
 *
 * Desktop build:
 *   g++ -O2 -DIK_ENABLE_TESTS -o so101kin_inv so101KinematicsInverse.cpp -lm
 *   g++ -O2 -DIK_ENABLE_TESTS -DIK_USE_FLOAT -o so101kin_inv_f32 so101KinematicsInverse.cpp -lm
 *
 * ESP32: Arduino IDE compiles this file automatically (no IK_ENABLE_TESTS).
 */

#ifndef SO101_KINEMATICS_INVERSE_H

/* ───────────────────────────────────────────────────────────────────────────────────────────────────────
   THE SEED TABLE: 32680 bytes of flash.  Uncomment the line below to leave it out.

       #define IK_NO_SEED_TABLE

   With it defined the table is not compiled and ik_table_seed() always answers false: the solver
   keeps the residual it already has and never re-starts from a known pose, which is what the
   firmware did before the table existed.  Measured over 383,292 requests, unreached position
   requests go from 5.18% to 36.58% -- a reach figure, not a correctness figure.
   ─────────────────────────────────────────────────────────────────────────────────────────────────────── */
#define IK_NO_SEED_TABLE
#define SO101_KINEMATICS_INVERSE_H

#include <cstdint>

#ifdef ARDUINO
  #ifndef IK_USE_FLOAT
    #define IK_USE_FLOAT
  #endif
#endif
#ifdef IK_USE_FLOAT
  typedef float REAL;
#else
  typedef double REAL;
#endif

// ─── Forward kinematics ───────────────────────────────────────────────────

/**
 * Compute the fixed jaw tip position (3-vector) from 5 joint angles.
 */
void ik_fk_tip_pos(const REAL q[5], REAL pos_out[3]);

// ─── Analytical Jacobian ──────────────────────────────────────────────────

/**
 * Compute the 3×5 analytical position Jacobian (cross-product formula).
 */
void ik_jacobian_pos(const REAL q[5], REAL J[3][5]);

// ─── LM Solver ────────────────────────────────────────────────────────────

/**
 * Levenberg-Marquardt IK with fixed λ and box projection.
 *
 *   (JᵀJ + λI) Δq = −Jᵀ r
 *   q ← clip(q + Δq, lo, hi)
 *
 * All parameters are passed by pointer; no heap allocation.
 *
 * @param q_init      initial joint guess (5)
 * @param target_pos  target tip position (3)
 * @param target_ang  target angles for joints 3,4 (2)
 * @param lam         fixed damping factor
 * @param weight      weight on angle residual terms
 * @param max_iter    maximum LM iterations
 * @param tol         stop when ‖r‖ < tol
 * @param lo          lower joint limits (5)
 * @param hi          upper joint limits (5)
 * @param q_out       [out] solved joint values (5)
 * @param n_iter_out  [out] iterations used
 * @param res_out     [out] final residual norm
 */
void ik_solve_lm(const REAL q_init[5],
                 const REAL target_pos[3],
                 const REAL target_ang[2],
                 REAL lam, REAL weight, int max_iter, REAL tol,
                 const REAL lo[5], const REAL hi[5],
                 REAL q_out[5],
                 int* n_iter_out, REAL* res_out);

// ─── Compressed seed table ────────────────────────────────────────────────

/**
 * Look up a known joint pose near a requested tip position.
 *
 * The table lives in so101SeedTable.h and is a grid of IKT_CELL cubes over the reachable box.
 * Each cube holds up to IKT_KEEP joint poses whose tip positions were obtained by forward
 * kinematics, so every entry is a pose this arm is known to reach. The request's own cube AND its
 * 26 neighbours are searched, so a request landing on a cube face still finds a start; that
 * matters more at 0.10 m cells than it did at 0.05 m, because the search then spans 0.30 m.
 *
 * Candidates are scored by
 *     |tip - req|^2  +  lam^2 * ( wrap(q3 - ang0)^2 + wrap(q4 - ang1)^2 )
 * with wrap() folding an angle difference into (-pi, pi]. lam = 0 scores the tip alone and must
 * not read `ang` at all -- a position request carries no angles.
 *
 * Everything is decoded from int16, which is what lets the table fit on an ESP32: this geometry
 * costs 0.40 MiB as doubles and 31 KiB encoded, and it occupies flash, not RAM.
 *
 * @param req    requested tip position (3)
 * @param ang    requested wrist angles for joints 3 and 4 (2); ignored when lam == 0
 * @param lam    weight of the wrist term in the score
 * @param q_out  [out] the joint pose found (5)
 * @return true if a pose was found; false if the request lies outside the table box or no cube
 *         in the 27-cube block holds a pose. The caller must then fall back.
 */
bool ik_table_seed(const REAL req[3], const REAL ang[2], REAL lam, REAL q_out[5]);


// ─── Residual norm ─────────────────────────────────────────────────────────

/**
 * Residual norm of a candidate pose against a posed target, weighted like the LM solver weights
 * its own residuals: the three tip errors, plus sqrt(weight) times each wrist angle error.
 *
 * This is the quantity Xyz34Controller compares attempts against -- it is how "hold still" is
 * scored -- and it must not be compared with the residual a solver returns, which is measured
 * under different conditions when the box projection or the iteration cap bites.
 */
float ik_residual_norm(const REAL q[5],
                       const REAL target_pos[3],
                       const REAL target_ang[2], float weight);

#endif // SO101_KINEMATICS_INVERSE_H
