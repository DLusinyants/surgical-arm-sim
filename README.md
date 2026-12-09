# Surgical Robot Arm Simulator

A dependency-free C++17 library that simulates a 6-DOF robotic arm aligning a
guide-tube end effector to a planned surgical trajectory. It also estimates,
by Monte Carlo, how small hardware and tracking errors add up at the
instrument tip.

The arm uses UR5-like Denavit-Hartenberg geometry with a 150 mm guide tube on
the flange. Spine navigation robots work the same way: the arm holds the tube
on the planned screw trajectory and the surgeon passes instruments through it.

## What it does

- **Forward kinematics** (standard DH) and a **geometric Jacobian** for the
  tube opening, checked against finite differences in the tests.
- **Trajectory alignment** by damped-least-squares inverse kinematics:
  - puts the tube opening a set standoff above the entry point,
  - aligns the tube axis with the planned direction,
  - leaves rotation about the tube axis free (the redundant DOF),
  - limits step size and clamps to joint limits.
- **Error budget**: Monte Carlo over joint encoder noise, optical tracking
  error and instrument play inside the tube. It reports mean, 95th percentile
  and max tip error at screw depth, plus the fraction of trials under 2 mm.
- **CSV export** of the joint path, for plotting or for replay in a visualiser.

## Results

Alignment to five lumbosacral trajectories from the same ready pose:

```
level        iters   pos err mm  ang err deg     limits
L4 left         10       0.0001       0.0004         ok
L4 right        17       0.0000       0.0002         ok
L5 left         10       0.0006       0.0016         ok
L5 right        19       0.0001       0.0008         ok
S1 left         11       0.0001       0.0004         ok
```

Error budget at 45 mm depth (20,000 trials per row):

```
scenario                               mean      p95      max     <2 mm
encoder noise only (0.01 deg)         0.17mm    0.32mm    0.73mm    100.0%
tracking only (0.15 mm)               0.24mm    0.42mm    0.74mm    100.0%
tube play only (0.10 deg)             0.14mm    0.28mm    0.48mm    100.0%
all combined (nominal)                0.33mm    0.58mm    0.99mm    100.0%
worn tube (0.50 deg play)             0.77mm    1.48mm    2.77mm     99.6%
poor tracking (0.50 mm)               0.83mm    1.46mm    2.57mm     99.8%
loose joints (0.05 deg)               0.90mm    1.69mm    3.81mm     98.3%
```

Small angular errors matter because they are multiplied by the arm's reach
and the tube-plus-screw length. 0.05° of joint noise does more damage than
0.15 mm of tracking error.

## Build and run

```bash
cmake -S . -B build
cmake --build build
./build/arm_tests          # or: ctest --test-dir build
./build/align_demo path.csv
./build/error_budget 20000
```

No third-party libraries are needed. `include/arm/linalg.hpp` holds the small
fixed-size vector, transform and solver code.

## Layout

```
include/arm/linalg.hpp       Vec3, Mat4, small dense solver
include/arm/kinematics.hpp   DH arm model, FK, Jacobian, joint limits
include/arm/alignment.hpp    trajectory alignment (DLS IK) and Monte Carlo error budget
apps/align_demo.cpp          align to L4-S1 trajectories, export joint path
apps/error_budget.cpp        error budget table
tests/test_arm.cpp           FK, Jacobian, IK convergence, error model tests
```

## Next steps

- Model link compliance (deflection under instrument load).
- Add collision checks against the patient and table.
- Hook up to ROS 2 for visualisation in RViz.

## License

MIT
