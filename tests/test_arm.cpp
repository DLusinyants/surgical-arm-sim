// Self-contained tests (no framework needed). Run via `ctest` or ./arm_tests.

#include <cmath>
#include <cstdio>
#include <random>

#include "arm/alignment.hpp"

using namespace arm;

static int failures = 0;
#define CHECK(cond)                                                             \
    do {                                                                        \
        if (!(cond)) {                                                          \
            std::printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond);         \
            ++failures;                                                         \
        }                                                                       \
    } while (0)

static bool near(double a, double b, double tol) { return std::fabs(a - b) <= tol; }

static void test_fk_zero_pose() {
    // Known UR5 flange position at q = 0: (a2 + a3, -(d4 + d6), d1 - d5).
    Arm robot = Arm::ur5_with_guide_tube();
    Joints q{};
    const Vec3 flange = robot.frames(q)[kDof].position();
    CHECK(near(flange.x, -817.25, 1e-6));
    CHECK(near(flange.y, -191.45, 1e-6));
    CHECK(near(flange.z, -5.491, 1e-6));
    // The guide tube extends the flange along its z axis.
    const Mat4 tool = robot.tool_pose(q);
    CHECK(near((tool.position() - flange).norm(), robot.tube_length(), 1e-9));
}

static void test_jacobian_matches_finite_difference() {
    Arm robot = Arm::ur5_with_guide_tube();
    Joints q{0.3, -1.2, 1.4, -0.8, -1.5, 0.4};
    const Jacobian J = robot.jacobian(q);
    const double h = 1e-6;
    for (int i = 0; i < kDof; ++i) {
        Joints qp = q, qm = q;
        qp[i] += h; qm[i] -= h;
        const Vec3 dp = (robot.tool_pose(qp).position() - robot.tool_pose(qm).position()) / (2 * h);
        CHECK(near(J[0][i], dp.x, 1e-3));
        CHECK(near(J[1][i], dp.y, 1e-3));
        CHECK(near(J[2][i], dp.z, 1e-3));
    }
}

static void test_alignment_reaches_random_reachable_targets() {
    Arm robot = Arm::ur5_with_guide_tube();
    const Joints home{0.0, deg2rad(-90), deg2rad(90), deg2rad(-90), deg2rad(-90), 0.0};
    std::mt19937 rng(7);
    std::uniform_real_distribution<double> jitter(-0.5, 0.5);
    int converged = 0;
    const int n = 25;
    for (int k = 0; k < n; ++k) {
        // Build a target the robot can certainly reach: FK of a nearby configuration.
        Joints q_true = home;
        for (auto& v : q_true) v += jitter(rng);
        const Mat4 pose = robot.tool_pose(q_true);
        const double standoff = 20.0;
        const Vec3 dir = pose.column(2);
        const Trajectory t{pose.position() + dir * standoff, dir};
        const AlignResult r = align_to_trajectory(robot, home, t);
        converged += r.converged;
        CHECK(robot.within_limits(r.q));
        if (r.converged) {
            CHECK(r.position_error_mm < 0.01);
            CHECK(r.angle_error_deg < 0.01);
        }
    }
    CHECK(converged == n);
}

static void test_monte_carlo_zero_noise_is_exact() {
    Arm robot = Arm::ur5_with_guide_tube();
    const Joints home{0.0, deg2rad(-90), deg2rad(90), deg2rad(-90), deg2rad(-90), 0.0};
    const Trajectory t{{-480, -120, -150}, Vec3{0.25, 0.05, -1.0}.normalized()};
    const AlignResult a = align_to_trajectory(robot, home, t);
    CHECK(a.converged);
    const ErrorStats s = tip_error_monte_carlo(robot, a.q, t, 20.0, 45.0, {0, 0, 0}, 200);
    CHECK(s.max_mm < 0.05);
    CHECK(near(s.within_2mm, 1.0, 1e-12));
}

static void test_more_noise_means_more_error() {
    Arm robot = Arm::ur5_with_guide_tube();
    const Joints home{0.0, deg2rad(-90), deg2rad(90), deg2rad(-90), deg2rad(-90), 0.0};
    const Trajectory t{{-480, -120, -150}, Vec3{0.25, 0.05, -1.0}.normalized()};
    const AlignResult a = align_to_trajectory(robot, home, t);
    const ErrorStats low = tip_error_monte_carlo(robot, a.q, t, 20.0, 45.0, {0.01, 0.1, 0.1}, 3000);
    const ErrorStats high = tip_error_monte_carlo(robot, a.q, t, 20.0, 45.0, {0.05, 0.5, 0.5}, 3000);
    CHECK(high.mean_mm > low.mean_mm);
    CHECK(high.p95_mm > low.p95_mm);
}

int main() {
    test_fk_zero_pose();
    test_jacobian_matches_finite_difference();
    test_alignment_reaches_random_reachable_targets();
    test_monte_carlo_zero_noise_is_exact();
    test_more_noise_means_more_error();
    if (failures) {
        std::printf("%d check(s) failed\n", failures);
        return 1;
    }
    std::printf("all tests passed\n");
    return 0;
}
