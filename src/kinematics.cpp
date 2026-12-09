#include "arm/kinematics.hpp"

#include <algorithm>
#include <cmath>

namespace arm {

namespace {

Mat4 dh_transform(const DHParam& p, double theta) {
    const double ct = std::cos(theta), st = std::sin(theta);
    const double ca = std::cos(p.alpha), sa = std::sin(p.alpha);
    Mat4 t;
    t.m = {ct, -st * ca, st * sa, p.a * ct,
           st, ct * ca, -ct * sa, p.a * st,
           0, sa, ca, p.d,
           0, 0, 0, 1};
    return t;
}

}  // namespace

Arm::Arm(std::array<DHParam, kDof> dh, Joints q_min, Joints q_max, double tube_length_mm)
    : dh_(dh), q_min_(q_min), q_max_(q_max), tube_length_(tube_length_mm) {}

Arm Arm::ur5_with_guide_tube() {
    const double h = kPi / 2;
    std::array<DHParam, kDof> dh{{{0.0, h, 89.159},
                                  {-425.0, 0.0, 0.0},
                                  {-392.25, 0.0, 0.0},
                                  {0.0, h, 109.15},
                                  {0.0, -h, 94.65},
                                  {0.0, 0.0, 82.3}}};
    Joints lo, hi;
    lo.fill(-2 * kPi);
    hi.fill(2 * kPi);
    lo[2] = -kPi; hi[2] = kPi;  // elbow
    return Arm(dh, lo, hi, 150.0);
}

std::array<Mat4, kDof + 1> Arm::frames(const Joints& q) const {
    std::array<Mat4, kDof + 1> f;
    f[0] = Mat4::identity();
    for (int i = 0; i < kDof; ++i) f[i + 1] = f[i] * dh_transform(dh_[i], q[i]);
    return f;
}

Mat4 Arm::tool_pose(const Joints& q) const {
    return frames(q)[kDof] * Mat4::translation({0, 0, tube_length_});
}

Jacobian Arm::jacobian(const Joints& q) const {
    const auto f = frames(q);
    const Vec3 p_tool = (f[kDof] * Mat4::translation({0, 0, tube_length_})).position();
    Jacobian J{};
    for (int i = 0; i < kDof; ++i) {
        const Vec3 z = f[i].column(2);
        const Vec3 v = z.cross(p_tool - f[i].position());
        J[0][i] = v.x; J[1][i] = v.y; J[2][i] = v.z;
        J[3][i] = z.x; J[4][i] = z.y; J[5][i] = z.z;
    }
    return J;
}

bool Arm::within_limits(const Joints& q) const {
    for (int i = 0; i < kDof; ++i)
        if (q[i] < q_min_[i] || q[i] > q_max_[i]) return false;
    return true;
}

Joints Arm::clamp(const Joints& q) const {
    Joints out;
    for (int i = 0; i < kDof; ++i) out[i] = std::clamp(q[i], q_min_[i], q_max_[i]);
    return out;
}

}  // namespace arm
