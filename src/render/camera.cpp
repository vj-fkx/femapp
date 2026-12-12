#include <fem/render/camera.hpp>

#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <cmath>
#include <numbers>
#include <optional>

namespace fem::render {

namespace {

constexpr double kPi = std::numbers::pi;
constexpr double kHalfPi = kPi / 2.0;
constexpr double kDegToRad = kPi / 180.0;

constexpr double kFovY = 45.0 * kDegToRad;
constexpr double kOrbitRadPerPixel = 0.5 * kDegToRad;
constexpr double kZoomBase = 1.15;
constexpr double kFitMargin = 1.1;
constexpr double kDepthRangeFactor = 100.0;
constexpr double kDefaultRegionHalfSize = 10.0;

// Elevation of the isometric view: atan(1 / sqrt(2)).
const double kIsometricPitch = std::atan(1.0 / std::numbers::sqrt2);

double wrapAngle(double angle)
{
    return std::remainder(angle, 2.0 * kPi);
}

std::array<Vec3, 8> corners(const Aabb& box)
{
    const Vec3& lo = box.min;
    const Vec3& hi = box.max;
    return {Vec3(lo.x(), lo.y(), lo.z()), Vec3(hi.x(), lo.y(), lo.z()),
            Vec3(lo.x(), hi.y(), lo.z()), Vec3(hi.x(), hi.y(), lo.z()),
            Vec3(lo.x(), lo.y(), hi.z()), Vec3(hi.x(), lo.y(), hi.z()),
            Vec3(lo.x(), hi.y(), hi.z()), Vec3(hi.x(), hi.y(), hi.z())};
}

bool isUsable(const Aabb& box)
{
    const bool finite = box.min.allFinite() && box.max.allFinite();
    const bool ordered = (box.max.array() >= box.min.array()).all();
    return finite && ordered && (box.max - box.min).norm() > 0.0;
}

} // namespace

Aabb defaultSceneBounds()
{
    return {.min = Vec3(-kDefaultRegionHalfSize, -kDefaultRegionHalfSize, 0.0),
            .max = Vec3(kDefaultRegionHalfSize, kDefaultRegionHalfSize, 0.0)};
}

Camera::Camera()
{
    setStandardView(StandardView::Isometric);
    fit(defaultSceneBounds());
}

void Camera::setViewportSize(int widthPx, int heightPx)
{
    if (widthPx <= 0 || heightPx <= 0) {
        return;
    }
    m_width = widthPx;
    m_height = heightPx;
}

void Camera::orbit(double deltaXPx, double deltaYPx)
{
    m_twist = 0.0;
    m_yaw = wrapAngle(m_yaw - kOrbitRadPerPixel * deltaXPx);
    m_pitch = std::clamp(m_pitch + kOrbitRadPerPixel * deltaYPx, -kHalfPi, kHalfPi);
}

void Camera::orbitAbout(const Vec3& pivot, double deltaXPx, double deltaYPx)
{
    // Rotation taking the camera basis before the orbit to the basis after it,
    // applied to the target around the pivot; the eye follows.
    Eigen::Matrix3d before;
    before << right(), up(), forward();
    orbit(deltaXPx, deltaYPx);
    Eigen::Matrix3d after;
    after << right(), up(), forward();
    m_target = pivot + after * before.transpose() * (m_target - pivot);
}

void Camera::pan(const Vec2& fromPx, const Vec2& toPx)
{
    // Both points on the work plane when possible, so that the grabbed grid
    // point follows the cursor and the target keeps its height.
    const std::optional<Vec3> from = workPlanePoint(fromPx);
    const std::optional<Vec3> to = workPlanePoint(toPx);
    if (from && to) {
        m_target -= *to - *from;
        return;
    }
    m_target -= focalPlanePoint(toPx) - focalPlanePoint(fromPx);
}

void Camera::zoomAt(const Vec2& cursorPx, double wheelSteps, const std::optional<Vec3>& anchorHint)
{
    const double newDistance =
        std::clamp(m_distance * std::pow(kZoomBase, -wheelSteps), kMinDistance, kMaxDistance);
    const double ratio = newDistance / m_distance;

    // Scaling the eye and the target towards the anchor by the same ratio
    // keeps the anchor on the same pixel, wherever it is. Anchoring on the work
    // plane keeps a target that is on the plane there while zooming in.
    const Vec3 anchor = anchorHint.value_or(anchorPoint(cursorPx));
    m_target = anchor + (m_target - anchor) * ratio;
    m_distance = newDistance;
}

void Camera::setStandardView(StandardView view)
{
    m_twist = 0.0;
    switch (view) {
    case StandardView::Front:
        m_yaw = -kHalfPi;
        m_pitch = 0.0;
        break;
    case StandardView::Back:
        m_yaw = kHalfPi;
        m_pitch = 0.0;
        break;
    case StandardView::Right:
        m_yaw = 0.0;
        m_pitch = 0.0;
        break;
    case StandardView::Left:
        m_yaw = kPi;
        m_pitch = 0.0;
        break;
    case StandardView::Top:
        m_yaw = -kHalfPi;
        m_pitch = kHalfPi;
        break;
    case StandardView::Bottom:
        m_yaw = -kHalfPi;
        m_pitch = -kHalfPi;
        break;
    case StandardView::Isometric:
        m_yaw = -kPi / 4.0;
        m_pitch = kIsometricPitch;
        break;
    }
}

std::optional<StandardView> Camera::standardView() const
{
    constexpr double kSame = 1e-9;
    if (std::abs(m_twist) > kSame) {
        return std::nullopt;
    }
    for (const StandardView view :
         {StandardView::Front, StandardView::Back, StandardView::Left, StandardView::Right,
          StandardView::Top, StandardView::Bottom, StandardView::Isometric}) {
        Camera standard;
        standard.setStandardView(view);
        if (std::abs(std::remainder(m_yaw - standard.m_yaw, 2.0 * kPi)) <= kSame &&
            std::abs(m_pitch - standard.m_pitch) <= kSame) {
            return view;
        }
    }
    return std::nullopt;
}

void Camera::fit(const Aabb& bounds)
{
    const Aabb box = isUsable(bounds) ? bounds : defaultSceneBounds();
    const Vec3 center = 0.5 * (box.min + box.max);

    const Vec3 r = right();
    const Vec3 u = up();
    const Vec3 f = forward();
    const double tanV = tanHalfFov();
    const double tanH = tanV * aspectRatio();

    // Smallest distance at which every corner is inside the frame. In
    // perspective, a corner at depth z (along the viewing direction, relative
    // to the centre) and lateral offset x needs |x| <= (distance + z) * tan;
    // in the orthographic projection the depth does not matter.
    // The margin widens the lateral offsets, so the limiting corner always
    // ends up at 1 / kFitMargin of the half-frame.
    const bool perspective = m_projection == Projection::Perspective;
    double required = 0.0;
    for (const Vec3& corner : corners(box)) {
        const Vec3 offset = corner - center;
        const double depth = perspective ? offset.dot(f) : 0.0;
        required = std::max(required, kFitMargin * std::abs(offset.dot(r)) / tanH - depth);
        required = std::max(required, kFitMargin * std::abs(offset.dot(u)) / tanV - depth);
    }

    m_target = center;
    m_distance = std::clamp(required, kMinDistance, kMaxDistance);
}

void Camera::setPose(const Vec3& target, double yaw, double pitch, double distance, double twist)
{
    if (!target.allFinite() || !std::isfinite(yaw) || !std::isfinite(pitch) ||
        !std::isfinite(distance) || !std::isfinite(twist)) {
        return;
    }
    m_target = target;
    m_yaw = wrapAngle(yaw);
    m_pitch = std::clamp(pitch, -kHalfPi, kHalfPi);
    m_distance = std::clamp(distance, kMinDistance, kMaxDistance);
    m_twist = wrapAngle(twist);
}

void Camera::setPlanView(const Vec3& origin, const Vec3& x, const Vec3& y, const Aabb& bounds)
{
    const Vec3 z = x.cross(y);
    if (!(z.norm() > 0.0) || !z.allFinite() || !origin.allFinite()) {
        return;
    }
    const Vec3 toEye = z.normalized(); // the camera looks along -toEye
    m_pitch = std::asin(std::clamp(toEye.z(), -1.0, 1.0));
    const double horizontal = std::hypot(toEye.x(), toEye.y());
    constexpr double kVertical = 1e-12;
    // Looking straight up or down the yaw is free: the one that puts x to
    // the right with no twist.
    m_yaw = horizontal > kVertical ? std::atan2(toEye.y(), toEye.x()) : std::atan2(-x.x(), x.y());
    m_twist = 0.0;
    // The twist that turns the right of the screen onto x.
    const Vec3 r = right();
    const Vec3 u = up();
    const Vec3 along = x.normalized();
    const double twist = wrapAngle(std::atan2(along.dot(u), along.dot(r)));
    // A rounding, not a twist: the plan view of the World is the Top view.
    constexpr double kNoTwist = 1e-12;
    m_twist = std::abs(twist) <= kNoTwist ? 0.0 : twist;
    if (isUsable(bounds)) {
        fit(bounds);
        return;
    }
    const Aabb around = defaultSceneBounds();
    fit({.min = around.min + origin, .max = around.max + origin});
}

Vec3 Camera::forward() const
{
    const double cosPitch = std::cos(m_pitch);
    return {-cosPitch * std::cos(m_yaw), -cosPitch * std::sin(m_yaw), -std::sin(m_pitch)};
}

Vec3 Camera::right() const
{
    // Written directly from the yaw so that it stays defined when looking
    // straight down or up, where a cross product with Z would vanish.
    const Vec3 level(-std::sin(m_yaw), std::cos(m_yaw), 0.0);
    if (m_twist == 0.0) {
        return level;
    }
    return std::cos(m_twist) * level + std::sin(m_twist) * level.cross(forward());
}

Vec3 Camera::up() const
{
    return right().cross(forward());
}

Vec3 Camera::position() const
{
    return m_target - m_distance * forward();
}

double Camera::worldUnitsPerPixel() const
{
    return 2.0 * m_distance * tanHalfFov() / static_cast<double>(m_height);
}

Mat4 Camera::viewMatrixRelativeToTarget() const
{
    const Vec3 r = right();
    const Vec3 u = up();
    const Vec3 f = forward();

    Mat4 view = Mat4::Identity();
    view.block<1, 3>(0, 0) = r.transpose();
    view.block<1, 3>(1, 0) = u.transpose();
    view.block<1, 3>(2, 0) = -f.transpose();
    // The eye sits at -distance * forward from the target.
    view(2, 3) = -m_distance;
    return view;
}

Mat4 Camera::viewMatrix() const
{
    Mat4 translation = Mat4::Identity();
    translation.block<3, 1>(0, 3) = -m_target;
    return viewMatrixRelativeToTarget() * translation;
}

Mat4 Camera::projectionMatrix() const
{
    const double tanV = tanHalfFov();
    const double aspect = aspectRatio();

    Mat4 projection = Mat4::Zero();
    if (m_projection == Projection::Perspective) {
        const double zNear = m_distance / kDepthRangeFactor;
        const double zFar = m_distance * kDepthRangeFactor;
        projection(0, 0) = 1.0 / (tanV * aspect);
        projection(1, 1) = 1.0 / tanV;
        projection(2, 2) = zFar / (zNear - zFar);
        projection(2, 3) = zNear * zFar / (zNear - zFar);
        projection(3, 2) = -1.0;
    } else {
        // The visible height at the target matches the perspective one.
        const double halfHeight = m_distance * tanV;
        const double zNear = -m_distance * kDepthRangeFactor;
        const double zFar = m_distance * kDepthRangeFactor;
        projection(0, 0) = 1.0 / (halfHeight * aspect);
        projection(1, 1) = 1.0 / halfHeight;
        projection(2, 2) = 1.0 / (zNear - zFar);
        projection(2, 3) = zNear / (zNear - zFar);
        projection(3, 3) = 1.0;
    }
    return projection;
}

Ray Camera::rayThrough(const Vec2& pixel) const
{
    const double ndcX = 2.0 * pixel.x() / static_cast<double>(m_width) - 1.0;
    const double ndcY = 1.0 - 2.0 * pixel.y() / static_cast<double>(m_height);
    const double tanV = tanHalfFov();
    const double tanH = tanV * aspectRatio();

    const Vec3 lateral = right() * (ndcX * tanH) + up() * (ndcY * tanV);
    if (m_projection == Projection::Perspective) {
        return {.origin = position(), .direction = (forward() + lateral).normalized()};
    }
    return {.origin = position() + lateral * m_distance, .direction = forward()};
}

Vec3 Camera::focalPlanePoint(const Vec2& pixel) const
{
    const Ray ray = rayThrough(pixel);
    const Vec3 f = forward();
    // The ray never runs parallel to the focal plane: its direction always has
    // a positive component along the viewing direction.
    const double t = (m_target - ray.origin).dot(f) / ray.direction.dot(f);
    return ray.origin + t * ray.direction;
}

std::optional<Vec3> Camera::workPlanePoint(const Vec2& pixel) const
{
    return planePoint(pixel, Vec3::Zero(), Vec3::UnitZ());
}

std::optional<Vec3> Camera::planePoint(const Vec2& pixel, const Vec3& origin,
                                       const Vec3& normal) const
{
    const Ray ray = rayThrough(pixel);
    const double across = ray.direction.dot(normal);
    if (across == 0.0 || !std::isfinite(across)) {
        return std::nullopt;
    }
    const double t = (origin - ray.origin).dot(normal) / across;
    if (!(t > 0.0)) {
        return std::nullopt;
    }
    const Vec3 point = ray.origin + t * ray.direction;
    // Beyond the far clipping plane the point is not visible, and near the
    // horizon a small mouse move would send the view very far away.
    const double depth = (point - position()).dot(forward());
    if (depth > kDepthRangeFactor * m_distance) {
        return std::nullopt;
    }
    return point;
}

Vec3 Camera::anchorPoint(const Vec2& pixel) const
{
    return workPlanePoint(pixel).value_or(focalPlanePoint(pixel));
}

double Camera::aspectRatio() const noexcept
{
    return static_cast<double>(m_width) / static_cast<double>(m_height);
}

double Camera::tanHalfFov() const noexcept
{
    return std::tan(kFovY / 2.0);
}

} // namespace fem::render
