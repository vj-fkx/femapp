#pragma once

#include <Eigen/Core>
#include <cstdint>
#include <optional>

namespace fem::render {

using Vec2 = Eigen::Vector2d;
using Vec3 = Eigen::Vector3d;
using Mat4 = Eigen::Matrix4d;

enum class Projection : std::uint8_t { Perspective, Orthographic };

enum class StandardView : std::uint8_t { Front, Back, Left, Right, Top, Bottom, Isometric };

// Axis-aligned bounding box.
struct Aabb
{
    Vec3 min = Vec3::Zero();
    Vec3 max = Vec3::Zero();
};

struct Ray
{
    Vec3 origin = Vec3::Zero();
    Vec3 direction = Vec3::UnitZ(); // unit length
};

// Region framed when there is nothing else to show: the default grid area.
[[nodiscard]] Aabb defaultSceneBounds();

// Turntable camera: it looks at a target point from a given distance, with the
// world Z axis pointing up on screen unless the view is twisted about its
// direction (the plan view of a UCS, REQ-019-10). All math is in double
// precision and independent of Qt and of the GPU.
//
// Pixel coordinates have their origin at the top-left corner, Y pointing down.
class Camera
{
public:
    // Starts in the isometric view, perspective projection, framing
    // defaultSceneBounds().
    Camera();

    // Ignored when either dimension is not positive.
    void setViewportSize(int widthPx, int heightPx);
    [[nodiscard]] int viewportWidth() const noexcept { return m_width; }
    [[nodiscard]] int viewportHeight() const noexcept { return m_height; }

    // Rotates around the target. Positive deltaX moves the scene to the right.
    // The twist goes back to zero.
    void orbit(double deltaXPx, double deltaYPx);
    // Like orbit, but turning the camera around `pivot` (REQ-002-13): the
    // pivot keeps its pixel and the Z axis stays vertical on the screen.
    void orbitAbout(const Vec3& pivot, double deltaXPx, double deltaYPx);
    // Moves the view so that the point under `fromPx` ends up under `toPx`.
    void pan(const Vec2& fromPx, const Vec2& toPx);
    // Zooms keeping the point under the cursor fixed. Positive steps zoom in.
    // `anchor` is that point when the caller knows it (the mesh under the
    // cursor, REQ-002-14); otherwise the work plane or the focal plane.
    void zoomAt(const Vec2& cursorPx, double wheelSteps,
                const std::optional<Vec3>& anchor = std::nullopt);
    void setStandardView(StandardView view);
    // REQ-018-12: the standard view the camera looks from now, by its yaw
    // and pitch (pan, zoom and the projection keep it); none after an orbit,
    // and none with a twist (REQ-019-10).
    [[nodiscard]] std::optional<StandardView> standardView() const;
    void setProjection(Projection projection) noexcept { m_projection = projection; }
    // Frames `bounds`; an empty or invalid box frames defaultSceneBounds().
    void fit(const Aabb& bounds);
    // REQ-014-12: puts the camera back in a saved pose. The yaw is wrapped,
    // the pitch and the distance are clamped like the other moves do; a
    // saved pose comes back exactly. Ignored when any value is not finite.
    // The twist is wrapped too; none by default.
    void setPose(const Vec3& target, double yaw, double pitch, double distance, double twist = 0.0);
    // REQ-019-10: looks at the plane of `x` and `y` from the side of x cross
    // y, with `x` to the right on the screen, framing `bounds` (an empty or
    // invalid box: defaultSceneBounds() about `origin`).
    void setPlanView(const Vec3& origin, const Vec3& x, const Vec3& y, const Aabb& bounds);

    [[nodiscard]] Projection projection() const noexcept { return m_projection; }
    [[nodiscard]] const Vec3& target() const noexcept { return m_target; }
    [[nodiscard]] double distance() const noexcept { return m_distance; }
    [[nodiscard]] double yaw() const noexcept { return m_yaw; }
    [[nodiscard]] double pitch() const noexcept { return m_pitch; }
    // REQ-019-10: the rotation of the view about its direction, radians;
    // positive turns the right of the screen toward its up. Orbits, standard
    // views and setPose without it zero it; pan and zoom keep it.
    [[nodiscard]] double twist() const noexcept { return m_twist; }

    [[nodiscard]] Vec3 forward() const; // viewing direction
    [[nodiscard]] Vec3 right() const;
    [[nodiscard]] Vec3 up() const;
    [[nodiscard]] Vec3 position() const;

    // Size of one pixel, in world units, at the target.
    [[nodiscard]] double worldUnitsPerPixel() const;

    // View matrix for coordinates given relative to the target. Its entries
    // stay small whatever the target is, so it converts to float safely.
    [[nodiscard]] Mat4 viewMatrixRelativeToTarget() const;
    [[nodiscard]] Mat4 viewMatrix() const;
    // Right-handed, depth in [0, 1], Y up in clip space.
    [[nodiscard]] Mat4 projectionMatrix() const;

    [[nodiscard]] Ray rayThrough(const Vec2& pixel) const;
    // Point under `pixel` on the plane through the target that faces the camera.
    [[nodiscard]] Vec3 focalPlanePoint(const Vec2& pixel) const;
    // Point under `pixel` on the plane through `origin` with `normal`, when
    // the ray meets it in front of the camera and within the depth range;
    // nullopt otherwise (REQ-019-07).
    [[nodiscard]] std::optional<Vec3> planePoint(const Vec2& pixel, const Vec3& origin,
                                                 const Vec3& normal) const;
    // planePoint on the plane Z = 0.
    [[nodiscard]] std::optional<Vec3> workPlanePoint(const Vec2& pixel) const;
    // Point that zoom and pan keep under the cursor: workPlanePoint() when it
    // exists, focalPlanePoint() otherwise.
    [[nodiscard]] Vec3 anchorPoint(const Vec2& pixel) const;

    static constexpr double kMinDistance = 1e-6;
    static constexpr double kMaxDistance = 1e12;

private:
    [[nodiscard]] double aspectRatio() const noexcept;
    [[nodiscard]] double tanHalfFov() const noexcept;

    Vec3 m_target = Vec3::Zero();
    double m_yaw = 0.0;   // radians; azimuth of the camera around Z
    double m_pitch = 0.0; // radians; elevation, in [-pi/2, pi/2]
    double m_twist = 0.0; // radians; about the viewing direction
    double m_distance = 1.0;
    Projection m_projection = Projection::Orthographic; // REQ-002-19
    int m_width = 1;
    int m_height = 1;
};

} // namespace fem::render
