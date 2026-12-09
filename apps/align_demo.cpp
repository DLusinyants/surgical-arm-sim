// Align the guide tube to a set of planned pedicle screw trajectories and
// report convergence. Writes the joint path of the first alignment to CSV.
//
//   ./align_demo [path.csv]

#include <cstdio>
#include <fstream>
#include <string>

#include "arm/alignment.hpp"

using namespace arm;

int main(int argc, char** argv) {
    const Arm robot = Arm::ur5_with_guide_tube();
    // Ready pose: arm raised over the table.
    const Joints home{0.0, deg2rad(-90), deg2rad(90), deg2rad(-90), deg2rad(-90), 0.0};

    // Entry points ~0.5 m in front of the base on a prone patient's back,
    // trajectories angled into the body (-z) with medial/caudal tilt.
    struct Case { const char* name; Trajectory t; };
    const Case cases[] = {
        {"L4 left ", {{-480, -120, -150}, Vec3{0.25, 0.05, -1.0}.normalized()}},
        {"L4 right", {{-480, -150, -150}, Vec3{-0.25, 0.05, -1.0}.normalized()}},
        {"L5 left ", {{-450, -120, -160}, Vec3{0.30, -0.15, -1.0}.normalized()}},
        {"L5 right", {{-450, -150, -160}, Vec3{-0.30, -0.15, -1.0}.normalized()}},
        {"S1 left ", {{-420, -115, -175}, Vec3{0.35, -0.30, -1.0}.normalized()}},
    };

    std::printf("%-9s %8s %12s %12s %10s\n", "level", "iters", "pos err mm", "ang err deg", "limits");
    AlignResult first;
    bool have_first = false;
    for (const auto& c : cases) {
        const AlignResult r = align_to_trajectory(robot, home, c.t);
        std::printf("%-9s %8d %12.4f %12.4f %10s%s\n", c.name, r.iterations,
                    r.position_error_mm, r.angle_error_deg,
                    robot.within_limits(r.q) ? "ok" : "VIOLATED",
                    r.converged ? "" : "  (not converged)");
        if (!have_first) { first = r; have_first = true; }
    }

    const std::string out = argc > 1 ? argv[1] : "align_path.csv";
    std::ofstream csv(out);
    csv << "iter,q1,q2,q3,q4,q5,q6,tool_x,tool_y,tool_z\n";
    for (size_t i = 0; i < first.path.size(); ++i) {
        const auto& q = first.path[i];
        const Vec3 p = robot.tool_pose(q).position();
        csv << i;
        for (double v : q) csv << ',' << v;
        csv << ',' << p.x << ',' << p.y << ',' << p.z << '\n';
    }
    std::printf("\njoint path for first case written to %s\n", out.c_str());
    return 0;
}
