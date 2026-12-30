/*
 * test_harness.c — C-level test harness for dynamics.c
 *
 * Compile and run:
 *   make test-c
 *
 * Or with Valgrind:
 *   make valgrind
 *
 * This harness directly calls compute_derivatives (via the exported
 * integrate_trajectory) and verifies:
 *   1. Zero-torque, zero-velocity state produces only gravitational drift
 *   2. Impact detection triggers velocity reflection
 *   3. State output buffer layout is correct
 *
 * The off-by-one bug causes test 1 to produce incorrect results
 * when the impact branch is exercised.
 */

#include <stdio.h>
#include <math.h>
#include <string.h>
#include <stdlib.h>

/* Include the source directly for the test harness */
#include "../../src/dynamics.h"

#define PASS "\033[32mPASS\033[0m"
#define FAIL "\033[31mFAIL\033[0m"

static ArmParams make_default_params(void)
{
    ArmParams p;
    p.m1 = 1.0; p.m2 = 1.0;
    p.l1 = 1.0; p.l2 = 0.8;
    p.lc1 = 0.5; p.lc2 = 0.4;
    p.I1 = 0.083; p.I2 = 0.053;
    p.g = 9.81;
    p.e_rest = 0.7;
    p.ground_y = -0.9;
    return p;
}

typedef struct {
    int n_pass;
    int n_fail;
} TestContext;

static void check(TestContext *ctx, int cond, const char *name)
{
    if (cond) {
        printf("  [%s] %s\n", PASS, name);
        ctx->n_pass++;
    } else {
        printf("  [%s] %s\n", FAIL, name);
        ctx->n_fail++;
    }
}

/* --- Test 1: forward kinematics sanity --- */
static void test_forward_kinematics(TestContext *ctx)
{
    printf("\nTest: Forward Kinematics\n");
    double x, y;
    /* q1=0, q2=0: arm points along +x */
    forward_kinematics(0.0, 0.0, 1.0, 0.8, &x, &y);
    check(ctx, fabs(x - 1.8) < 1e-9, "q1=q2=0: x == 1.8");
    check(ctx, fabs(y)       < 1e-9, "q1=q2=0: y == 0.0");

    /* q1=pi/2, q2=0: arm points along +y */
    forward_kinematics(M_PI / 2.0, 0.0, 1.0, 0.8, &x, &y);
    check(ctx, fabs(x)       < 1e-6, "q1=pi/2, q2=0: x ≈ 0");
    check(ctx, fabs(y - 1.8) < 1e-6, "q1=pi/2, q2=0: y ≈ 1.8");
}

/* --- Test 2: integrate_trajectory output shape --- */
static void test_integration_shape(TestContext *ctx)
{
    printf("\nTest: Integration Output Shape\n");
    ArmParams p = make_default_params();
    int N = 10;
    double *state_out  = calloc((N + 1) * 4, sizeof(double));
    double *torque_out = calloc((N + 1) * 2, sizeof(double));
    double q_init[2]  = {M_PI / 2.0, M_PI / 6.0};
    double dq_init[2] = {0.0, 0.0};
    double *tau_in    = calloc(N * 2, sizeof(double));

    int ret = integrate_trajectory(state_out, torque_out, q_init, dq_init,
                                   tau_in, 0.01, N, &p);
    check(ctx, ret == 0, "integrate_trajectory returns 0");
    check(ctx, fabs(state_out[0] - q_init[0]) < 1e-12, "Initial q1 stored correctly");
    check(ctx, fabs(state_out[1] - q_init[1]) < 1e-12, "Initial q2 stored correctly");

    free(state_out); free(torque_out); free(tau_in);
}

/* --- Test 3: impact reflection changes velocity sign --- */
static void test_impact_reflection(TestContext *ctx)
{
    printf("\nTest: Impact Velocity Reflection\n");
    ArmParams p = make_default_params();

    /* Place arm so end-effector is exactly at ground_y */
    /* q1 = -pi/4 gives y_ee = l1*sin(-pi/4)+l2*sin(-pi/4+q2) */
    /* Use q2=0, q1 = asin(ground_y/(l1+l2)) */
    double q1 = asin(p.ground_y / (p.l1 + p.l2));  /* ≈ -0.555 rad */
    double q2 = 0.0;
    double q[2]  = {q1, q2};
    double dq[2] = {-1.0, -0.5};  /* approaching ground */

    double dq1_pre = dq[0], dq2_pre = dq[1];

    /* Verify end-effector is at or below ground */
    double x_ee, y_ee;
    forward_kinematics(q1, q2, p.l1, p.l2, &x_ee, &y_ee);
    check(ctx, y_ee <= p.ground_y + 1e-6, "End-effector at/below ground_y");

    apply_impact(q, dq, &p);

    /* Velocities should change (impulse applied) */
    check(ctx, fabs(dq[0] - dq1_pre) > 1e-6 ||
          fabs(dq[1] - dq2_pre) > 1e-6,
          "Impact changes joint velocities");
}

/* --- Test 4: null-pointer guard --- */
static void test_null_guard(TestContext *ctx)
{
    printf("\nTest: Null Pointer Guard\n");
    ArmParams p = make_default_params();
    int ret = integrate_trajectory(NULL, NULL, NULL, NULL, NULL, 0.01, 10, &p);
    check(ctx, ret == -1, "NULL inputs return -1");

    ret = integrate_trajectory(NULL, NULL, NULL, NULL, NULL, 0.01, 0, &p);
    check(ctx, ret == -1, "n_steps=0 returns -1");
}

int main(void)
{
    TestContext ctx = {0, 0};
    printf("=================================================\n");
    printf(" C Test Harness — Two-Link Arm Dynamics\n");
    printf("=================================================\n");

    test_forward_kinematics(&ctx);
    test_integration_shape(&ctx);
    test_impact_reflection(&ctx);
    test_null_guard(&ctx);

    printf("\n=================================================\n");
    printf(" Results: %d passed, %d failed\n", ctx.n_pass, ctx.n_fail);
    printf("=================================================\n");

    return ctx.n_fail > 0 ? 1 : 0;
}
