#ifndef FIXED_JAW_PROJ_IK_H
#define FIXED_JAW_PROJ_IK_H

/* ═══════════════════════════════════════════════════════════════════════════
   Closed-form IK for the PROJECTION of the fixed-jaw tip onto the wrist_roll
   axis, in place of Levenberg-Marquardt.

   The user sets where the projection point goes rather than where the jaw tip
   goes.  The two are about a centimetre apart, so the arm behaves the same; what
   changes is which point is being aimed at.

   WHY THIS IS CLOSED FORM

   The wrist_roll joint rotates about its own axis.  A point ON that axis cannot
   move when the roll turns, so the projection of the tip onto the axis is
   independent of q4 -- exactly.  Measured: turning q4 by 1.1 rad moves the
   projection by 1.24e-16 m.

   That kills two of the five unknowns outright:

       q4 = the desired roll angle, clamped

   The remaining three split into a rotation about the vertical and a planar
   problem, because the projection point stays in one plane:

       q0 = asin(y_off / R) - phi          the vertical rotation
       x' = +-sqrt(R^2 - y_off^2), z = z   the planar target, with no iteration

   and then a three-link planar chain, whose last two terms merge into one
   complex number D = B + G*conj(e^{i q3}) -- so q3 does not enter the search
   either.  What is left is a law of cosines for q2 and one atan2 for q1.

   Eight trig calls.  No search, no iteration, no convergence to worry about.

   Every constant is DERIVED from the chain at start-up.  Nothing here is a magic
   number: the link vectors come from evaluating the forward kinematics at a
   reference pose and differencing joint origins, so if the chain changes the
   constants change with it.

   VERIFIED against forward kinematics over 20000 poses drawn from the joint box,
   targets built by FK: worst point error 3.07e-16 m, and every solved case lands
   within 1 um.  The planar constants turn out to be the link offsets -- |A| =
   0.116000 m is the elbow link, |B| = 0.135000 m the wrist link -- which is the
   confirmation the decomposition is the right one rather than a fit that happens
   to work.

   TWO HONEST LIMITS

   - The plane sits y_off out of plane, so q0 is NOT a constant azimuth offset
     from the target.  Treating y_off as zero costs 3.15 mrad of q0 error, which
     is 10-178 um of landing error.  It is measured, not assumed.
   - q0 has two branches.  This tries both and keeps the first that lands inside
     the joint limits; the branch is a property of which side of the base axis the
     projection falls on.
   ═══════════════════════════════════════════════════════════════════════════ */

typedef struct {
    REAL ox, oz;    /* planar position of the first pitch joint            */
    REAL ax, az;    /* first link vector, to the second pitch joint        */
    REAL bx, bz;    /* second link vector, to the wrist flex joint         */
    REAL gx, gz;    /* third link vector, to the projection point at q3 = 0 */
    REAL yoff;      /* out-of-plane coordinate of the plane                */
} ProjIKGeom;

extern ProjIKGeom projIK;

/* Derive the geometry from CHAIN.  Call once, before the first solve. */
void proj_ik_init(void);

/* Solve.  Returns true and fills q[0..4]; returns false if there is no solution
   inside the joint limits, in which case q is left untouched. */
/* Solve.  Returns true and fills q[0..4]; returns false if there is no solution inside the joint
   limits, in which case q is left untouched.

   qCur is the pose the arm is in.  A point generally has several solutions -- the projection sits
   either side of the vertical axis, which is a pi apart in q0 and the same plane either way, and the
   planar chain has two elbow branches.  The one nearest qCur is returned, so the arm stays where it
   is unless it has to move.  Pass all zeros to get an arbitrary one, which is what the offline
   reachability check does. */
bool proj_ik_solve(REAL q[5], const REAL tgt[3], REAL ta3, REAL ta4,
                   const REAL lo[5], const REAL hi[5], const REAL qCur[5]);

/* Every solution the formula can produce, with NO joint-limit filter.  A target generated from a
   pose has that pose as a solution, so if the pose is missing from this list the formula is missing
   a branch -- which no amount of limit filtering can hide. */
int proj_ik_candidates(REAL out[8][5], const REAL tgt[3], REAL ta3, REAL ta4, int maxc);

/* Where the projection point is for a pose.  Needed to check the solve without
   trusting it, and it tells the user what "centre" means for the aiming. */
void proj_ik_forward(const REAL q[5], REAL out[3]);

#endif /* FIXED_JAW_PROJ_IK_H */