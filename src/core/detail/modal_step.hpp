#pragma once

// Feature 034 (design 034 §4.4): one modal equation over one step.

namespace fem::core::detail {

// q'' + c q' + omega^2 q = p, solved exactly over a step for a load p linear
// in it (Nigam and Jennings), from the values at its start and the loads at
// both ends:
//   q1 = qq q0 + qv v0 + q0p p0 + q1p p1
//   v1 = vq q0 + vv v0 + v0p p0 + v1p p1
// For any damping, a rigid body (omega = 0) and steps from far below to far
// above the period.
struct ModalStep
{
    double qq = 1.0;
    double qv = 0.0;
    double q0p = 0.0;
    double q1p = 0.0;
    double vq = 0.0;
    double vv = 1.0;
    double v0p = 0.0;
    double v1p = 0.0;
};

[[nodiscard]] ModalStep modalStep(double omega2, double c, double step);

} // namespace fem::core::detail
