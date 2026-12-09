// Forward kinematics and Jacobian for a 6-DOF serial arm (standard DH convention)
// carrying a guide-tube end effector.
#pragma once

#include <array>

#include "arm/linalg.hpp"

namespace arm {

constexpr int kDof = 6;
using Joints = std::array<double, kDof>;
using Jacobian = std::array<std::array<double, kDof>, 6>;  // rows: vx vy vz wx wy wz

struct DHParam {
    double a;      // link length (mm)
    double alpha;  // link twist (rad)
    double d;      // link offset (mm)
};

class Arm {
public:
    Arm(std::array<DHParam, kDof> dh, Joints q_min, Joints q_max, double tube_length_mm);

    // UR5-like geometry (mm) with a 150 mm guide tube on the flange.
    static Arm ur5_with_guide_tube();

    // Pose of the guide tube's distal opening. Its z axis is the tube axis.
    Mat4 tool_pose(const Joints& q) const;

    // Frames 0..6 (base, then after each joint), without the tool.
    std::array<Mat4, kDof + 1> frames(const Joints& q) const;

    // Geometric Jacobian of the tool point.
    Jacobian jacobian(const Joints& q) const;

    bool within_limits(const Joints& q) const;
    Joints clamp(const Joints& q) const;

    const Joints& q_min() const { return q_min_; }
    const Joints& q_max() const { return q_max_; }
    double tube_length() const { return tube_length_; }

private:
    std::array<DHParam, kDof> dh_;
    Joints q_min_, q_max_;
    double tube_length_;
};

}  // namespace arm
