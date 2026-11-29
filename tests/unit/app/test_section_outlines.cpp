// Feature 013 (design §5.4; REQ-013-08): the outline of a section in its
// principal axes, as the extruded bars draw it.

#include "section_geometry.hpp"
#include "section_outlines.hpp"

#include <fem/core/section.hpp>

#include <catch2/catch_test_macros.hpp>

#include <Eigen/Core>
#include <cmath>
#include <cstddef>
#include <vector>

namespace {

namespace c = fem::core;
using Eigen::Vector2d;

// The area, first and second moments of the material (holes subtracted) of
// the rings, by the polygon formulas.
struct Moments
{
    double area = 0.0;
    Vector2d first = Vector2d::Zero(); // integral of (y, z)
    double yy = 0.0;                   // integral of y^2
    double zz = 0.0;                   // integral of z^2
    double yz = 0.0;                   // integral of y z
};

Moments momentsOf(const fem::render::SectionOutline& outline)
{
    Moments m;
    for (std::size_t r = 0; r < outline.rings.size(); ++r) {
        const auto& ring = outline.rings[r];
        Moments ringMoments;
        for (std::size_t i = 0; i < ring.size(); ++i) {
            const Vector2d& p = ring[i];
            const Vector2d& q = ring[(i + 1) % ring.size()];
            const double cross = p.x() * q.y() - q.x() * p.y();
            ringMoments.area += cross / 2;
            ringMoments.first += cross * (p + q) / 6;
            ringMoments.yy += cross * (p.x() * p.x() + p.x() * q.x() + q.x() * q.x()) / 12;
            ringMoments.zz += cross * (p.y() * p.y() + p.y() * q.y() + q.y() * q.y()) / 12;
            ringMoments.yz +=
                cross * (2 * p.x() * p.y() + p.x() * q.y() + q.x() * p.y() + 2 * q.x() * q.y()) /
                24;
        }
        // Each ring counted positive, then added or subtracted.
        const double sign = (ringMoments.area < 0.0 ? -1.0 : 1.0) * (outline.holes[r] ? -1.0 : 1.0);
        m.area += sign * ringMoments.area;
        m.first += sign * ringMoments.first;
        m.yy += sign * ringMoments.yy;
        m.zz += sign * ringMoments.zz;
        m.yz += sign * ringMoments.yz;
    }
    return m;
}

c::Section shaped(c::SectionShape shape)
{
    c::Section section;
    section.name = "S";
    section.shape = std::move(shape);
    return section;
}

} // namespace

// AC-5: each shape, moved to its centroid and turned to its principal axes:
// the first moments and the product of inertia of the outline vanish there.
TEST_CASE("the outline of a section in its principal axes", "[app][section][outline]")
{
    for (const c::SectionShape& shape :
         {c::SectionShape{c::Rectangle{.b = 0.3, .h = 0.5}},
          c::SectionShape{c::ISection{.h = 0.4, .bf = 0.2, .tf = 0.015, .tw = 0.01}},
          c::SectionShape{c::Angle{.b = 0.1, .h = 0.15, .t = 0.01}},
          c::SectionShape{c::Channel{.h = 0.3, .bf = 0.1, .tf = 0.012, .tw = 0.008}},
          c::SectionShape{c::Tee{.h = 0.25, .bf = 0.2, .tf = 0.02, .tw = 0.01}},
          c::SectionShape{c::RectangularTube{.b = 0.2, .h = 0.3, .t = 0.01}}}) {
        CAPTURE(shape.index());
        const c::Section section = shaped(shape);
        const auto properties = c::sectionProperties(section);
        REQUIRE(properties.has_value());
        const c::SectionProperties& p = properties.value_or(c::SectionProperties{});
        const fem::render::SectionOutline outline = fem::app::sectionOutline(section);
        CHECK_FALSE(outline.generic);
        REQUIRE(outline.rings.size() == outline.holes.size());
        const Moments m = momentsOf(outline);
        const double size = std::sqrt(m.area);
        CHECK(std::abs(m.area - p.area) <= 1e-12 * p.area);
        CHECK(m.first.norm() <= 1e-12 * m.area * size);
        CHECK(std::abs(m.yz) <= 1e-9 * std::max(m.yy, m.zz));
        // Back in the drawing: the rings of outlineOf.
        const auto drawing = fem::app::outlineOf(shape);
        REQUIRE(drawing.size() == outline.rings.size());
        for (std::size_t r = 0; r < drawing.size(); ++r) {
            for (std::size_t i = 0; i < drawing[r].points.size(); ++i) {
                CHECK((fem::app::toDrawing(p, outline.rings[r][i]) - drawing[r].points[i]).norm() <=
                      1e-12 * size);
            }
        }
    }
}

// The angle has turned principal axes; the tube, a hole; the rectangle
// keeps its sides along y' and z'.
TEST_CASE("the outlines of particular sections", "[app][section][outline]")
{
    SECTION("a rectangle about its centroid")
    {
        const fem::render::SectionOutline o =
            fem::app::sectionOutline(shaped(c::Rectangle{.b = 0.3, .h = 0.5}));
        REQUIRE(o.rings.size() == 1);
        double yMax = 0.0;
        double zMax = 0.0;
        for (const Vector2d& p : o.rings.front()) {
            yMax = std::max(yMax, std::abs(p.x()));
            zMax = std::max(zMax, std::abs(p.y()));
        }
        // h along the local y, b along z (the core's rectangle).
        CHECK(std::abs(std::max(yMax, zMax) - 0.25) <= 1e-15);
        CHECK(std::abs(std::min(yMax, zMax) - 0.15) <= 1e-15);
    }
    SECTION("an angle: principal axes at an angle to its legs")
    {
        const c::Section angle = shaped(c::Angle{.b = 0.1, .h = 0.15, .t = 0.01});
        const auto properties = c::sectionProperties(angle);
        REQUIRE(properties.has_value());
        CHECK(std::abs(properties.value_or(c::SectionProperties{}).principalAngle) > 0.1);
    }
    SECTION("a tube: its hole")
    {
        const fem::render::SectionOutline o =
            fem::app::sectionOutline(shaped(c::CircularTube{.d = 0.3, .t = 0.02}));
        REQUIRE(o.rings.size() == 2);
        CHECK_FALSE(o.holes[0]);
        CHECK(o.holes[1]);
    }
    SECTION("a polygon with a hole")
    {
        c::SolidPolygon polygon;
        polygon.regions.push_back(
            {.outline = {Vector2d(0, 0), Vector2d(0.4, 0), Vector2d(0.4, 0.3), Vector2d(0, 0.3)},
             .holes = {{Vector2d(0.1, 0.1), Vector2d(0.2, 0.1), Vector2d(0.2, 0.2),
                        Vector2d(0.1, 0.2)}}});
        polygon.meshSize = 0.02;
        const c::Section section = shaped(polygon);
        const fem::render::SectionOutline o = fem::app::sectionOutline(section);
        REQUIRE(o.rings.size() == 2);
        CHECK(o.holes[1]);
        const Moments m = momentsOf(o);
        CHECK(std::abs(m.area - (0.12 - 0.01)) <= 1e-12);
        CHECK(m.first.norm() <= 1e-9 * m.area);
    }
    SECTION("a generic section: the square of its area")
    {
        c::Section generic;
        generic.name = "G";
        generic.area = 0.04;
        generic.inertiaY = 1e-4;
        generic.inertiaZ = 2e-4;
        generic.torsionConstant = 1e-4;
        const fem::render::SectionOutline o = fem::app::sectionOutline(generic);
        CHECK(o.generic);
        REQUIRE(o.rings.size() == 1);
        CHECK(std::abs(momentsOf(o).area - 0.04) <= 1e-15);
        c::Section empty;
        empty.name = "E";
        CHECK(fem::app::sectionOutline(empty).rings.empty());
    }
}
