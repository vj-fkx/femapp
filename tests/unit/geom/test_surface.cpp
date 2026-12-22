// Feature 027: the surfaces, open shells in the shape of the solids
// (REQ-027-01, 02, 10; ADR 0026).

#include "detail/solid_shape.hpp"

#include <fem/geom/drawing.hpp>
#include <fem/geom/solid.hpp>
#include <fem/geom/surface.hpp>

#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepPrimAPI_MakePrism.hxx>
#include <BRep_Builder.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Compound.hxx>
#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <gp_Pnt.hxx>
#include <gp_Vec.hxx>

#include <Eigen/Geometry>

using namespace fem::geom;
using Catch::Approx;

namespace {

// A 4 x 3 rectangle in the plane y = 0: the line from (0,0,0) to (4,0,0)
// swept by 3 along z.
SurfaceEntity rectangle()
{
    const TopoDS_Edge edge =
        BRepBuilderAPI_MakeEdge(gp_Pnt(0.0, 0.0, 0.0), gp_Pnt(4.0, 0.0, 0.0)).Edge();
    const TopoDS_Shape face = BRepPrimAPI_MakePrism(edge, gp_Vec(0.0, 0.0, 3.0)).Shape();
    auto surface = detail::surfaceOf(face);
    REQUIRE(surface.has_value());
    return *surface;
}

} // namespace

TEST_CASE("an open shell is a surface with the caches of a solid", "[geom][surface]")
{
    const SurfaceEntity surface = rectangle();
    REQUIRE(surface.shape != nullptr);
    CHECK(surface.shape->open());
    CHECK_THROWS_AS(surface.shape->solid(), std::logic_error);

    const SolidMesh& mesh = solidMesh(surface);
    REQUIRE(mesh.faceStart.size() == 1);
    CHECK(mesh.indices.size() >= 6);
    double area = 0.0;
    for (std::size_t i = 0; i + 2 < mesh.indices.size(); i += 3) {
        const Vec3& a = mesh.positions[mesh.indices[i]];
        area += 0.5 * (mesh.positions[mesh.indices[i + 1]] - a)
                          .cross(mesh.positions[mesh.indices[i + 2]] - a)
                          .norm();
    }
    CHECK(area == Approx(12.0));

    CHECK(solidEdges(surface).size() == 4); // the boundary, no seam
    const Box& box = solidBox(surface);
    CHECK(box.min.isApprox(Vec3(0.0, 0.0, 0.0), 1e-9));
    CHECK((box.max - Vec3(4.0, 0.0, 3.0)).norm() < 1e-9);

    const SurfaceSummary summary = surfaceSummary(surface);
    CHECK(summary.area == Approx(12.0));
    CHECK(summary.faces == 1);
    CHECK((summary.centroid - Vec3(2.0, 0.0, 1.5)).norm() < 1e-9);
    CHECK(solidSummary(SolidEntity{.shape = surface.shape}).volume == 0.0);

    // A surface is not swept.
    CHECK_FALSE(solidSweeps(SolidEntity{.shape = surface.shape}).has_value());
}

TEST_CASE("a surface moves, keeps its options, and is an entity", "[geom][surface]")
{
    SurfaceEntity surface = rectangle();
    surface.mesh.size = 0.5;
    const SurfaceEntity moved =
        transformed(surface, Eigen::Affine3d(Eigen::Translation3d(Vec3(1.0, 2.0, 3.0))));
    CHECK(moved.shape->open());
    CHECK(moved.mesh == surface.mesh);
    CHECK((surfaceSummary(moved).centroid - Vec3(3.0, 2.0, 4.5)).norm() < 1e-9);
    CHECK((solidBox(moved).max - Vec3(5.0, 2.0, 6.0)).norm() < 1e-9);

    const Entity entity{.id = EntityId{1}, .shape = surface};
    CHECK(isSurface(entity));
    CHECK(isLeftOutByCuts(entity));
    CHECK(bodyOf(entity.shape) == surface.shape.get());
    const Entity shifted = translated(entity, Vec3(0.0, 1.0, 0.0), EntityId{2});
    CHECK((surfaceSummary(std::get<SurfaceEntity>(shifted.shape)).centroid - Vec3(2.0, 1.0, 1.5))
              .norm() < 1e-9);
    CHECK(std::get<SurfaceEntity>(shifted.shape).mesh.size == 0.5);
    CHECK(surface == surface);
}

TEST_CASE("a closed shell or nothing is no surface", "[geom][surface]")
{
    CHECK_FALSE(detail::surfaceOf(TopoDS_Shape()).has_value());
    const TopoDS_Shape box = BRepPrimAPI_MakeBox(1.0, 2.0, 3.0).Shape();
    CHECK(detail::surfaceOf(box).error() == SolidProblem::Invalid);
    // Two of its faces apart: not one piece.
    TopExp_Explorer it(box, TopAbs_FACE);
    const TopoDS_Shape first = it.Current();
    it.Next();
    const TopoDS_Shape second = it.Current(); // the opposite face
    BRep_Builder builder;
    TopoDS_Compound both;
    builder.MakeCompound(both);
    builder.Add(both, first);
    builder.Add(both, second);
    CHECK_FALSE(detail::surfaceOf(both).has_value());
}
