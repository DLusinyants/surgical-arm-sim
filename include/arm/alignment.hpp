// Align the guide tube to a planned surgical trajectory, and estimate how
// encoder, tracking and tube-clearance errors add up at the instrument tip.
#pragma once

#include <cstdint>
#include <vector>

#include "arm/kinematics.hpp"

namespace arm {

struct Trajectory {
    Vec3 entry;      // entry point on the bone surface (mm, robot base frame)
    Vec3 direction;  // unit vector pointing into the patient
};

struct AlignOptions {
    double standoff_mm = 20.0;   // tube opening sits this far above the entry point
    double damping = 5.0;        // damped least squares lambda (mm-scale)
    double max_step_rad = 0.1;   // per-iteration joint step limit
    double pos_tol_mm = 0.01;
    double ang_tol_deg = 0.01;
    int max_iters = 500;
};

struct AlignResult {
    Joints q{};
    double position_error_mm = 0;
    double angle_error_deg = 0;
    int iterations = 0;
    bool converged = false;
    std::vector<Joints> path;    // joint configuration at each iteration
};

// Damped-least-squares inverse kinematics. Drives the tube opening to
// entry - standoff * direction and the tube axis onto direction. Rotation about
// the tube axis is left free (the redundant DOF). Joint limits are enforced.
AlignResult align_to_trajectory(const Arm& arm, const Joints& q_start,
                                const Trajectory& target, const AlignOptions& opt = {});

struct ErrorModel {
    double joint_sigma_deg = 0.01;    // encoder / backlash noise per joint
    double tracking_sigma_mm = 0.15;  // optical tracking error at the patient reference
    double tube_play_deg = 0.1;       // instrument wobble inside the guide tube
};

struct ErrorStats {
    double mean_mm = 0, p95_mm = 0, max_mm = 0;
    double within_2mm = 0;            // fraction of trials with tip error < 2 mm
    std::vector<double> samples;
};

// Monte Carlo estimate of instrument tip error at depth_mm past the entry point.
ErrorStats tip_error_monte_carlo(const Arm& arm, const Joints& q_aligned,
                                 const Trajectory& target, double standoff_mm,
                                 double depth_mm, const ErrorModel& model,
                                 int trials, std::uint32_t seed = 42);

}  // namespace arm
