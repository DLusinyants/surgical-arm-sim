#include "arm/alignment.hpp"

#include <algorithm>
#include <cmath>
#include <random>

namespace arm {

namespace {

// Error between current tool pose and the target: 3 position + 3 rotation terms.
std::array<double, 6> pose_error(const Mat4& tool, const Vec3& p_goal, const Vec3& z_goal) {
    const Vec3 ep = p_goal - tool.position();
    const Vec3 er = tool.column(2).cross(z_goal);   // axis-alignment error, |er| = sin(angle)
    return {ep.x, ep.y, ep.z, er.x, er.y, er.z};
}

double angle_between_deg(const Vec3& a, const Vec3& b) {
    const double c = std::clamp(a.normalized().dot(b.normalized()), -1.0, 1.0);
    return rad2deg(std::acos(c));
}

// Random unit vector within ~sigma radians of axis.
Vec3 perturb_axis(const Vec3& axis, double sigma_rad, std::mt19937& rng) {
    std::normal_distribution<double> n(0.0, sigma_rad);
    const Vec3 helper = std::fabs(axis.z) < 0.9 ? Vec3{0, 0, 1} : Vec3{1, 0, 0};
    const Vec3 u = axis.cross(helper).normalized();
    const Vec3 v = axis.cross(u);
    return (axis + u * n(rng) + v * n(rng)).normalized();
}

}  // namespace

AlignResult align_to_trajectory(const Arm& arm, const Joints& q_start,
                                const Trajectory& target, const AlignOptions& opt) {
    const Vec3 dir = target.direction.normalized();
    const Vec3 goal = target.entry - dir * opt.standoff_mm;
    // Rotation errors are unitless; scale them so 1 degree ~ 1 mm in the solve.
    const double w_rot = 180.0 / kPi;

    AlignResult res;
    Joints q = arm.clamp(q_start);
    res.path.push_back(q);

    for (int it = 0; it < opt.max_iters; ++it) {
        const Mat4 tool = arm.tool_pose(q);
        auto e = pose_error(tool, goal, dir);
        res.position_error_mm = std::sqrt(e[0] * e[0] + e[1] * e[1] + e[2] * e[2]);
        res.angle_error_deg = angle_between_deg(tool.column(2), dir);
        res.iterations = it;
        if (res.position_error_mm < opt.pos_tol_mm && res.angle_error_deg < opt.ang_tol_deg) {
            res.converged = true;
            break;
        }

        Jacobian J = arm.jacobian(q);
        for (int c = 0; c < kDof; ++c)
            for (int r = 3; r < 6; ++r) J[r][c] *= w_rot;
        for (int r = 3; r < 6; ++r) e[r] *= w_rot;

        // dq = J^T (J J^T + lambda^2 I)^-1 e
        std::array<std::array<double, 6>, 6> A{};
        for (int r = 0; r < 6; ++r)
            for (int c = 0; c < 6; ++c) {
                double s = 0;
                for (int k = 0; k < kDof; ++k) s += J[r][k] * J[c][k];
                A[r][c] = s + (r == c ? opt.damping * opt.damping : 0.0);
            }
        const auto y = solve<6>(A, e);
        Joints dq{};
        double biggest = 0;
        for (int k = 0; k < kDof; ++k) {
            for (int r = 0; r < 6; ++r) dq[k] += J[r][k] * y[r];
            biggest = std::max(biggest, std::fabs(dq[k]));
        }
        const double scale = biggest > opt.max_step_rad ? opt.max_step_rad / biggest : 1.0;
        for (int k = 0; k < kDof; ++k) q[k] += dq[k] * scale;
        q = arm.clamp(q);
        res.path.push_back(q);
    }
    res.q = q;
    return res;
}

ErrorStats tip_error_monte_carlo(const Arm& arm, const Joints& q_aligned,
                                 const Trajectory& target, double standoff_mm,
                                 double depth_mm, const ErrorModel& model,
                                 int trials, std::uint32_t seed) {
    std::mt19937 rng(seed);
    std::normal_distribution<double> joint_noise(0.0, deg2rad(model.joint_sigma_deg));
    std::normal_distribution<double> track_noise(0.0, model.tracking_sigma_mm);

    const Vec3 dir = target.direction.normalized();
    const Vec3 planned_tip = target.entry + dir * depth_mm;

    ErrorStats st;
    st.samples.reserve(trials);
    for (int t = 0; t < trials; ++t) {
        Joints q = q_aligned;
        for (auto& qi : q) qi += joint_noise(rng);
        const Mat4 tool = arm.tool_pose(q);

        // The instrument leaves the tube along a slightly wobbled axis.
        const Vec3 axis = perturb_axis(tool.column(2), deg2rad(model.tube_play_deg), rng);
        Vec3 tip = tool.position() + axis * (standoff_mm + depth_mm);
        // Tracking error shifts where the robot believes the patient is.
        tip += Vec3{track_noise(rng), track_noise(rng), track_noise(rng)};

        st.samples.push_back((tip - planned_tip).norm());
    }

    std::vector<double> s = st.samples;
    std::sort(s.begin(), s.end());
    double sum = 0;
    int ok = 0;
    for (double v : s) { sum += v; ok += v < 2.0; }
    st.mean_mm = sum / s.size();
    st.p95_mm = s[static_cast<size_t>(0.95 * (s.size() - 1))];
    st.max_mm = s.back();
    st.within_2mm = static_cast<double>(ok) / s.size();
    return st;
}

}  // namespace arm
