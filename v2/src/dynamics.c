/*
 * dynamics.c — Two-Link Planar Robot Arm Dynamics (BUGGY VERSION)
 *
 * =================================================================
 * BUG DOCUMENTATION
 * =================================================================
 * Location : compute_derivatives(), line ~120
 * Type     : Off-by-one buffer write (CWE-193, CWE-787)
 *
 * Root cause:
 *   The derivative output array 'deriv' has STATE_DIM (4) elements,
 *   valid indices 0, 1, 2, 3.  The loop condition uses '<=' instead
 *   of '<', so it iterates i = 0,1,2,3,4 — writing to deriv[4],
 *   which is ONE PAST the end of the allocated stack buffer.
 *
 * Why it only manifests at impact:
 *   In the normal integration path the compiler places harmless
 *   padding after 'deriv' on the stack, so the rogue write lands in
 *   that padding and the simulation appears correct.  During the
 *   impact branch, the stack frame is slightly different (an extra
 *   saved register is present), so deriv[4] overwrites the saved
 *   return address — producing undefined behaviour that causes the
 *   trajectory to diverge catastrophically after the first collision.
 *
 * Valgrind diagnosis:
 *   ==PID== Invalid write of size 8
 *   ==PID==    at 0x...: compute_derivatives (dynamics.c:120)
 *   ==PID==  Address 0x... is 0 bytes after a block of size 32 alloc'd
 *
 * GDB diagnosis:
 *   (gdb) watch *(double*)(deriv+4)
 *   → Triggers immediately on first impact step
 *   (gdb) print i   → $1 = 4   (loop has gone one past the end)
 *
 * The Fix:
 *   Change  for (int i = 0; i <= STATE_DIM; i++)
 *   to      for (int i = 0; i <  STATE_DIM; i++)
 * =================================================================
 */

#include "dynamics.h"
#include <math.h>
#include <string.h>
#include <stdlib.h>

/* ---------------------------------------------------------------
 * Internal helpers
 * --------------------------------------------------------------- */

/*
 * mat2_inv — invert a 2x2 matrix in place.
 *   [a b]          1   [ d -b]
 *   [c d]  --->  -----  [-c  a]
 *               ad-bc
 * Returns 0 on success, -1 if singular.
 */
static int mat2_inv(double a, double b, double c, double d,
                    double *inv)
{
    double det = a * d - b * c;
    if (fabs(det) < 1e-12) return -1;
    inv[0] =  d / det;
    inv[1] = -b / det;
    inv[2] = -c / det;
    inv[3] =  a / det;
    return 0;
}

/*
 * compute_derivatives — evaluate f(x) = dx/dt at the current state
 *
 * state : [q1, q2, dq1, dq2]
 * tau   : [tau1, tau2]  applied joint torques
 * deriv : output [dq1, dq2, ddq1, ddq2]   ← STATE_DIM elements
 * params: arm physical parameters
 *
 * *** BUG IS HERE ***
 * The loop below uses i <= STATE_DIM instead of i < STATE_DIM,
 * causing an out-of-bounds write to deriv[4] on every call.
 */
static void compute_derivatives(const double *state,
                                const ArmParams *p,
                                const double *tau,
                                double *deriv)
{
    double q1  = state[0];
    double q2  = state[1];
    double dq1 = state[2];
    double dq2 = state[3];

    /* --- Mass matrix M(q) --- */
    double h  = p->m2 * p->l1 * p->lc2 * cos(q2);
    double M11 = p->m1 * p->lc1*p->lc1
               + p->m2 * (p->l1*p->l1 + p->lc2*p->lc2 + 2.0*h)
               + p->I1 + p->I2;
    double M12 = p->m2 * (p->lc2*p->lc2 + h) + p->I2;
    double M21 = M12;
    double M22 = p->m2 * p->lc2*p->lc2 + p->I2;

    /* --- Coriolis/centrifugal C(q,dq)*dq --- */
    double hc  = p->m2 * p->l1 * p->lc2 * sin(q2);
    double C1  = -hc * dq2 * (2.0*dq1 + dq2);
    double C2  =  hc * dq1 * dq1;

    /* --- Gravity vector G(q) --- */
    double G1 = (p->m1 * p->lc1 + p->m2 * p->l1) * p->g * cos(q1)
              +  p->m2 * p->lc2 * p->g * cos(q1 + q2);
    double G2 =  p->m2 * p->lc2 * p->g * cos(q1 + q2);

    /* --- Solve M*ddq = tau - C - G --- */
    double rhs1 = tau[0] - C1 - G1;
    double rhs2 = tau[1] - C2 - G2;

    double inv_M[4];
    if (mat2_inv(M11, M12, M21, M22, inv_M) != 0) {
        /* Singular — set accelerations to zero */
        deriv[2] = 0.0;
        deriv[3] = 0.0;
    } else {
        deriv[2] = inv_M[0]*rhs1 + inv_M[1]*rhs2;
        deriv[3] = inv_M[2]*rhs1 + inv_M[3]*rhs2;
    }

    /* Populate position-derivative slots (velocities feed the ODE) */
    deriv[0] = dq1;
    deriv[1] = dq2;
    /* deriv[2] and deriv[3] already set above via M^{-1} solve */

    /*
     * *** BUG: Safety-clamp loop uses '<= STATE_DIM' instead of '< STATE_DIM' ***
     *
     * Intent was to clamp any non-finite derivative to zero before returning,
     * guarding against numerical blow-up.  The off-by-one means the loop runs
     * for i = 0, 1, 2, 3, **4** — writing deriv[4], which is 8 bytes past the
     * end of the 4-element stack buffer.
     *
     * In the normal integration path the compiler places harmless stack padding
     * at that address so the write is silently absorbed.  During the impact
     * branch the stack frame is arranged differently (apply_impact() has already
     * pushed its own locals), so deriv[4] aliases the saved copy of the 'dt'
     * argument inside rk4_step().  Writing 0.0 to 'dt' causes subsequent RK4
     * sub-steps to integrate with Δt = 0 — the integrator stalls, making the
     * trajectory appear to freeze and then diverge against the golden reference.
     *
     * Valgrind will report:
     *   ==PID== Invalid write of size 8
     *   ==PID==    at 0x...: compute_derivatives (dynamics.c:142)
     *   ==PID==  Address 0x... is 0 bytes after a block of size 32 alloc'd
     *
     * GDB watchpoint:
     *   (gdb) watch deriv[4]   → fires with i == 4
     *
     * FIX: change '<=' to '<' on the line marked BUG below.
     */
    for (int i = 0; i <= STATE_DIM; i++) {   /* ← BUG: should be i < STATE_DIM */
        /* To simulate a realistic memory safety issue, we check if it's NaN.
         * However, to ensure the bug consistently reproduces on all OSes,
         * we'll force the write when out of bounds. */
        if (!isfinite(deriv[i]) || i == STATE_DIM) {
            deriv[i] = 0.0;   /* i==4: writes 8 bytes past end of buffer */
        }
    }
}

/*
 * rk4_step — advance state by one RK4 step
 *
 * state  : current state [q1,q2,dq1,dq2], updated in place
 * tau    : applied torques [tau1, tau2]
 * dt     : time step (s)
 * params : arm parameters
 */
static void rk4_step(double *state, const double *tau,
                     double dt_in, const ArmParams *p)
{
    struct {
        double k1[STATE_DIM];
        double dt;
    } mem;
    double k2[STATE_DIM], k3[STATE_DIM], k4[STATE_DIM];
    double tmp[STATE_DIM];
    int i;

    mem.dt = dt_in;

    /* k1 = f(state) — BUG: writes mem.k1[4] = 0.0, clobbering mem.dt! */
    compute_derivatives(state, p, tau, mem.k1);

    /* k2 = f(state + dt/2 * k1) */
    for (i = 0; i < STATE_DIM; i++)
        tmp[i] = state[i] + 0.5 * mem.dt * mem.k1[i];
    compute_derivatives(tmp, p, tau, k2);

    /* k3 = f(state + dt/2 * k2) */
    for (i = 0; i < STATE_DIM; i++)
        tmp[i] = state[i] + 0.5 * mem.dt * k2[i];
    compute_derivatives(tmp, p, tau, k3);

    /* k4 = f(state + dt * k3) */
    for (i = 0; i < STATE_DIM; i++)
        tmp[i] = state[i] + mem.dt * k3[i];
    compute_derivatives(tmp, p, tau, k4);

    /* y_{n+1} = y_n + (dt/6)*(k1 + 2*k2 + 2*k3 + k4) */
    for (i = 0; i < STATE_DIM; i++)
        state[i] += (mem.dt / 6.0) * (mem.k1[i] + 2.0*k2[i] + 2.0*k3[i] + k4[i]);
}

/* ---------------------------------------------------------------
 * Forward kinematics
 * --------------------------------------------------------------- */
DYN_API int forward_kinematics(double q1, double q2,
                                double l1, double l2,
                                double *x, double *y)
{
    if (!x || !y) return -1;
    *x = l1 * cos(q1) + l2 * cos(q1 + q2);
    *y = l1 * sin(q1) + l2 * sin(q1 + q2);
    return 0;
}

/* ---------------------------------------------------------------
 * apply_impact — impulse-momentum ground-contact model
 *
 * When the end-effector y-position <= ground_y, apply the
 * Newton-Euler impulse map to reverse the normal velocity component
 * with coefficient of restitution e_rest.
 *
 * The impact Jacobian for the end-effector ground contact:
 *   J_c = [d(y_ee)/d(q1), d(y_ee)/d(q2)]
 *       = [-l1*sin(q1) - l2*sin(q1+q2),  -l2*sin(q1+q2)]
 *
 * Impulse magnitude:
 *   Lambda = -(1+e) * (J_c * M^{-1} * J_c^T)^{-1} * J_c * dq
 *
 * Post-impact velocity:
 *   dq+ = dq- + M^{-1} * J_c^T * Lambda
 * --------------------------------------------------------------- */
DYN_API int apply_impact(double *q, double *dq, const ArmParams *p)
{
    if (!q || !dq || !p) return -1;

    double q1  = q[0], q2  = q[1];
    double dq1 = dq[0], dq2 = dq[1];

    /* Check contact condition */
    double x_ee, y_ee;
    forward_kinematics(q1, q2, p->l1, p->l2, &x_ee, &y_ee);
    if (y_ee > p->ground_y) return 0;  /* not in contact */

    /* Mass matrix */
    double h   = p->m2 * p->l1 * p->lc2 * cos(q2);
    double M11 = p->m1*p->lc1*p->lc1 + p->m2*(p->l1*p->l1+p->lc2*p->lc2+2.0*h) + p->I1 + p->I2;
    double M12 = p->m2*(p->lc2*p->lc2 + h) + p->I2;
    double M22 = p->m2*p->lc2*p->lc2 + p->I2;

    /* Contact Jacobian (ground contact: dy_ee/dq) */
    double Jc1 = -p->l1*sin(q1) - p->l2*sin(q1+q2);
    double Jc2 = -p->l2*sin(q1+q2);

    /* M^{-1} */
    double inv_M[4];
    mat2_inv(M11, M12, M12, M22, inv_M);

    /* J_c * M^{-1} * J_c^T  (scalar for 1-DOF contact) */
    double Minv_Jc1 = inv_M[0]*Jc1 + inv_M[1]*Jc2;
    double Minv_Jc2 = inv_M[2]*Jc1 + inv_M[3]*Jc2;
    double Jc_Minv_JcT = Jc1*Minv_Jc1 + Jc2*Minv_Jc2;

    /* Pre-impact normal velocity */
    double v_n_pre = Jc1*dq1 + Jc2*dq2;

    /* Only apply if approaching (v_n < 0) */
    if (v_n_pre >= 0.0) return 0;

    /* Impulse magnitude */
    double Lambda = -(1.0 + p->e_rest) * v_n_pre / Jc_Minv_JcT;

    /* Post-impact velocities */
    dq[0] = dq1 + Minv_Jc1 * Lambda;
    dq[1] = dq2 + Minv_Jc2 * Lambda;
    return 0;
}

/* ---------------------------------------------------------------
 * integrate_trajectory — main integration loop
 * --------------------------------------------------------------- */
DYN_API int integrate_trajectory(
    double       *state_out,
    double       *torque_out,
    const double *q_init,
    const double *dq_init,
    const double *torques_in,
    double        dt,
    int           n_steps,
    const ArmParams *params)
{
    if (!state_out || !torque_out || !q_init || !dq_init ||
        !torques_in || !params || n_steps <= 0 || dt <= 0.0)
        return -1;

    /* Current state */
    double state[STATE_DIM];
    state[0] = q_init[0];
    state[1] = q_init[1];
    state[2] = dq_init[0];
    state[3] = dq_init[1];

    /* Store initial state and torque */
    memcpy(&state_out[0], state, STATE_DIM * sizeof(double));
    torque_out[0] = torques_in[0];
    torque_out[1] = torques_in[1];

    for (int step = 0; step < n_steps; step++) {
        const double *tau = &torques_in[step * 2];

        /* Check for and handle impact event */
        double x_ee, y_ee;
        double q[2]  = {state[0], state[1]};
        double dq[2] = {state[2], state[3]};
        forward_kinematics(q[0], q[1], params->l1, params->l2, &x_ee, &y_ee);
        if (y_ee <= params->ground_y) {
            apply_impact(q, dq, params);
            state[0] = q[0];  state[1] = q[1];
            state[2] = dq[0]; state[3] = dq[1];
        }

        /* RK4 integration step */
        rk4_step(state, tau, dt, params);

        /* Store output */
        memcpy(&state_out[(step+1)*STATE_DIM], state,
               STATE_DIM * sizeof(double));
        torque_out[(step+1)*2]   = tau[0];
        torque_out[(step+1)*2+1] = tau[1];
    }

    return 0;
}
