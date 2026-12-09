#pragma once

// Feature 017 (design §4.2, §5): the geometry of the drafting edits, as
// pure functions on entities. The commands (modify_commands.cpp) only ask
// for the input and fold the results into one DrawingEdit.

#include <fem/geom/command_input.hpp>
#include <fem/geom/curve.hpp>
#include <fem/geom/drawing.hpp>

#include <Eigen/Core>
#include <optional>

namespace fem::geom {

// REQ-017-05, 09: x -> s * Q * (x - base) + base + shift, Q orthogonal
// (a rotation about Z, or a reflection in a vertical plane), s > 0.
struct Similarity
{
    Eigen::Matrix3d q = Eigen::Matrix3d::Identity();
    double scale = 1.0;
    Vec3 base = Vec3::Zero();
    Vec3 shift = Vec3::Zero();

    // A turn of `radians` counterclockwise about the vertical axis through
    // `base`.
    [[nodiscard]] static Similarity rotationZ(const Vec3& base, double radians);
    // A scaling by `factor` (> 0) about `base`.
    [[nodiscard]] static Similarity scaling(const Vec3& base, double factor);
    // The reflection in the vertical plane through a and b; std::nullopt
    // when a and b are within `tol` of each other in XY (the line is
    // vertical or has no length).
    [[nodiscard]] static std::optional<Similarity> mirror(const Vec3& a, const Vec3& b, double tol);

    [[nodiscard]] Vec3 apply(const Vec3& x) const;
    [[nodiscard]] bool reflects() const; // det(q) < 0
};

// REQ-017-05, 09 (design §5.1): the image of `entity` under `s`, of the
// same kind, with the id `id` and the same layer and color. Normals turn
// with Q, radii and axes scale with s; after a reflection the arcs swap
// their ends, the bulges change sign and the ellipse parameters are
// negated, so that every point of the curve is the image of a point of the
// original.
[[nodiscard]] Entity transformed(const Entity& entity, const Similarity& s, EntityId id);

// REQ-017-17, 29 (design §5.2): the part of `entity` from the parameter a
// to b of curveOf(entity), as a shape of the same kind: a circle gives an
// arc, a closed polyline an open one starting at a, and a spline an open
// clamped one without its fit points. On a closed entity b < a goes across
// the seam (there, the parameters of a spline piece past the seam are those
// of the curve plus its period). Throws std::invalid_argument for a point,
// for a == b, for b < a on an open entity, or for a or b outside the
// domain.
[[nodiscard]] EntityShape pieceOf(const Entity& entity, double a, double b);

// REQ-017-14, 15 (design §5.4): the parameter of the point of `curve`
// nearest the line of `ray` (the click), found on the chords of its
// approximation and refined by Newton on the distance to the line; among
// points within `tol` of the least distance, the smallest parameter.
[[nodiscard]] double pickParameter(const Curve& curve, const Ray& ray, double tol);

} // namespace fem::geom
