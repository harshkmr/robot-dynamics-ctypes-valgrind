#ifndef DYNAMICS_H
#define DYNAMICS_H

/*
 * dynamics.h — Two-Link Planar Robot Arm Dynamics
 *
 * State vector layout:
 *   state[0] = q1   (shoulder angle, radians)
 *   state[1] = q2   (elbow angle, radians, relative to link1)
 *   state[2] = dq1  (shoulder angular velocity, rad/s)
 *   state[3] = dq2  (elbow angular velocity, rad/s)
 *
 * Equations of motion (Euler-Lagrange):
 *   M(q) * ddq + C(q,dq)*dq + G(q) = tau
 * where:
 *   M  = inertia matrix (2x2, symmetric positive-definite)
 *   C  = Coriolis/centrifugal matrix (2x2)
 *   G  = gravity vector (2x1)
 *   tau= applied joint torques (2x1)
 */

#ifdef _WIN32
  #define DYN_API __declspec(dllexport)
#else
  #define DYN_API
#endif

/* Dimension of the state vector */
#define STATE_DIM 4

/* ---------------------------------------------------------------
 * ArmParams — physical parameters of the two-link arm
 * --------------------------------------------------------------- */
typedef struct {
    double m1;       /* link 1 mass (kg)                       */
    double m2;       /* link 2 mass (kg)                       */
    double l1;       /* link 1 total length (m)                */
    double l2;       /* link 2 total length (m)                */
    double lc1;      /* link 1 COM distance from joint 1 (m)   */
    double lc2;      /* link 2 COM distance from joint 2 (m)   */
    double I1;       /* link 1 moment of inertia (kg·m²)       */
    double I2;       /* link 2 moment of inertia (kg·m²)       */
    double g;        /* gravitational acceleration (m/s²)       */
    double e_rest;   /* coefficient of restitution [0,1]        */
    double ground_y; /* y-coordinate of ground plane (m)        */
} ArmParams;

/* ---------------------------------------------------------------
 * integrate_trajectory — run RK4 integration over n_steps
 *
 * Outputs:
 *   state_out  : buffer of size (n_steps+1)*STATE_DIM
 *                Row i = state at time i*dt
 *   torque_out : buffer of size (n_steps+1)*2
 *                Row i = [tau1, tau2] applied at step i
 *
 * Inputs:
 *   q_init     : initial joint angles [q1, q2]
 *   dq_init    : initial joint velocities [dq1, dq2]
 *   torques_in : applied torques per step, size n_steps*2
 *   dt         : time step (seconds)
 *   n_steps    : number of integration steps
 *   params     : pointer to arm parameters struct
 *
 * Returns 0 on success, -1 on error.
 * --------------------------------------------------------------- */
DYN_API int integrate_trajectory(
    double       *state_out,
    double       *torque_out,
    const double *q_init,
    const double *dq_init,
    const double *torques_in,
    double        dt,
    int           n_steps,
    const ArmParams *params
);

/* ---------------------------------------------------------------
 * forward_kinematics — compute end-effector Cartesian position
 *
 *   (x, y) = position of end-effector tip
 * --------------------------------------------------------------- */
DYN_API int forward_kinematics(
    double q1, double q2,
    double l1, double l2,
    double *x, double *y
);

/* ---------------------------------------------------------------
 * apply_impact — apply impulse-momentum impact model
 *
 * Modifies dq in-place when end-effector hits ground_y.
 * Uses coefficient of restitution e_rest.
 * Returns 0 on success, -1 on invalid pointers.
 * --------------------------------------------------------------- */
DYN_API int apply_impact(
    double *q,
    double *dq,
    const ArmParams *params
);

#endif /* DYNAMICS_H */
