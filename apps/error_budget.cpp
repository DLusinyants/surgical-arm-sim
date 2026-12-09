// Monte Carlo error budget: how encoder noise, optical tracking error and
// instrument play in the guide tube combine at the screw tip.
//
//   ./error_budget [trials]

#include <cstdio>
#include <cstdlib>

#include "arm/alignment.hpp"

using namespace arm;

int main(int argc, char** argv) {
    const int trials = argc > 1 ? std::atoi(argv[1]) : 20000;
    const Arm robot = Arm::ur5_with_guide_tube();
    const Joints home{0.0, deg2rad(-90), deg2rad(90), deg2rad(-90), deg2rad(-90), 0.0};
    const Trajectory t{{-480, -120, -150}, Vec3{0.25, 0.05, -1.0}.normalized()};
    const AlignOptions opt;
    const AlignResult a = align_to_trajectory(robot, home, t, opt);
    if (!a.converged) {
        std::fprintf(stderr, "alignment did not converge\n");
        return 1;
    }
    const double depth = 45.0;  // 45 mm screw

    std::printf("Tip error at %.0f mm depth, %d trials per row\n\n", depth, trials);
    std::printf("%-34s %8s %8s %8s %9s\n", "scenario", "mean", "p95", "max", "<2 mm");

    struct Row { const char* name; ErrorModel m; };
    const Row rows[] = {
        {"encoder noise only (0.01 deg)", {0.01, 0.0, 0.0}},
        {"tracking only (0.15 mm)", {0.0, 0.15, 0.0}},
        {"tube play only (0.10 deg)", {0.0, 0.0, 0.1}},
        {"all combined (nominal)", {0.01, 0.15, 0.1}},
        {"worn tube (0.50 deg play)", {0.01, 0.15, 0.5}},
        {"poor tracking (0.50 mm)", {0.01, 0.50, 0.1}},
        {"loose joints (0.05 deg)", {0.05, 0.15, 0.1}},
    };
    for (const auto& r : rows) {
        const ErrorStats s = tip_error_monte_carlo(robot, a.q, t, opt.standoff_mm, depth, r.m, trials);
        std::printf("%-34s %7.2fmm %7.2fmm %7.2fmm %8.1f%%\n", r.name, s.mean_mm, s.p95_mm,
                    s.max_mm, 100.0 * s.within_2mm);
    }
    return 0;
}
