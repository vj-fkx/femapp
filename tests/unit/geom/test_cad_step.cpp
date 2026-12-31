#include "detail/occt_exchange.hpp"

#include <fem/geom/cad_exchange.hpp>
#include <fem/geom/drawing.hpp>
#include <fem/geom/solid.hpp>
#include <fem/geom/surface.hpp>
#include <fem/geom/ucs.hpp>

#include <BRepBuilderAPI_MakeSolid.hxx>
#include <BRepBuilderAPI_Sewing.hxx>
#include <BRepGProp.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRep_Builder.hxx>
#include <GProp_GProps.hxx>
#include <IGESCAFControl_Writer.hxx>
#include <IGESControl_Controller.hxx>
#include <Interface_Static.hxx>
#include <NCollection_Sequence.hxx>
#include <TCollection_ExtendedString.hxx>
#include <TDF_Label.hxx>
#include <TDataStd_Name.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Compound.hxx>
#include <TopoDS_Shape.hxx>
#include <TopoDS_Shell.hxx>
#include <XCAFDoc_DocumentTool.hxx>
#include <XCAFDoc_ShapeTool.hxx>
#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <tbb/task_arena.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <mutex>
#include <numbers>
#include <random>
#include <stop_token>
#include <string>
#include <variant>
#include <vector>

// Feature 020, T03 (design §5.2, §5.3, §10; REQ-020-06, 26): the XCAF
// documents of STEP and IGES, written and read back through OpenCASCADE,
// the progress and the stop.

namespace {

namespace fs = std::filesystem;
using Catch::Approx;
using fem::geom::CadFormat;
using fem::geom::CadImport;
using fem::geom::CadProgress;
using fem::geom::CadReadReason;
using fem::geom::CadSkip;
using fem::geom::Color;
using fem::geom::EntityShape;
using fem::geom::readStepIges;
using fem::geom::SolidEntity;
using fem::geom::Vec3;
using fem::geom::detail::exchangeMutex;
using fem::geom::detail::lengthUnitOf;
using fem::geom::detail::newDocument;
using fem::geom::detail::readDocument;
using fem::geom::detail::writeStepDocument;

constexpr double kMillimetre = 1e-3;

// A folder of its own, removed at the end.
class TempFolder
{
public:
    TempFolder()
    {
        std::random_device random;
        m_path = fs::temp_directory_path() / ("femapp_cad_" + std::to_string(random()));
        fs::create_directories(m_path);
    }
    TempFolder(const TempFolder&) = delete;
    TempFolder& operator=(const TempFolder&) = delete;
    TempFolder(TempFolder&&) = delete;
    TempFolder& operator=(TempFolder&&) = delete;
    ~TempFolder()
    {
        std::error_code error;
        fs::remove_all(m_path, error);
    }
    [[nodiscard]] fs::path operator/(const char* name) const { return m_path / name; }

private:
    fs::path m_path;
};

// A document in millimetres with a box of 10 x 20 x 30.
occ::handle<TDocStd_Document> boxDocument()
{
    occ::handle<TDocStd_Document> document = newDocument(kMillimetre);
    XCAFDoc_DocumentTool::ShapeTool(document->Main())
        ->AddShape(BRepPrimAPI_MakeBox(10.0, 20.0, 30.0).Shape());
    return document;
}

std::vector<TopoDS_Shape> freeShapes(const occ::handle<TDocStd_Document>& document)
{
    NCollection_Sequence<TDF_Label> labels;
    XCAFDoc_DocumentTool::ShapeTool(document->Main())->GetFreeShapes(labels);
    std::vector<TopoDS_Shape> shapes;
    for (const TDF_Label& label : labels) {
        shapes.push_back(XCAFDoc_ShapeTool::GetShape(label));
    }
    return shapes;
}

double volumeOf(const TopoDS_Shape& shape)
{
    GProp_GProps properties;
    BRepGProp::VolumeProperties(shape, properties);
    return properties.Mass();
}

double areaOf(const TopoDS_Shape& shape)
{
    GProp_GProps properties;
    BRepGProp::SurfaceProperties(shape, properties);
    return properties.Mass();
}

fs::path writeStepBox(const TempFolder& folder)
{
    const fs::path file = folder / "box.step";
    REQUIRE(writeStepDocument(boxDocument(), file, CadProgress{}).has_value());
    return file;
}

} // namespace

TEST_CASE("a box written to STEP is read back in the unit asked", "[cad][step]")
{
    const TempFolder folder;
    const fs::path file = writeStepBox(folder);
    REQUIRE(fs::file_size(file) > 0);

    const auto millimetres = readDocument(file, CadFormat::Step, kMillimetre, CadProgress{});
    REQUIRE(millimetres.has_value());
    const auto shapes = freeShapes(millimetres->document);
    REQUIRE(shapes.size() == 1);
    CHECK(volumeOf(shapes.front()) == Approx(6000.0).epsilon(1e-6));

    const auto metres = readDocument(file, CadFormat::Step, 1.0, CadProgress{});
    REQUIRE(metres.has_value());
    const auto inMetres = freeShapes(metres->document);
    REQUIRE(inMetres.size() == 1);
    CHECK(volumeOf(inMetres.front()) == Approx(6000.0e-9).epsilon(1e-6));
}

TEST_CASE("a box written to IGES is read back", "[cad][iges]")
{
    const TempFolder folder;
    const fs::path file = folder / "box.igs";
    {
        // As geom does: the IGES settings are global (design §10).
        const std::scoped_lock lock(exchangeMutex());
        IGESControl_Controller::Init();
        Interface_Static::SetCVal("write.iges.unit", "MM");
        IGESCAFControl_Writer writer;
        REQUIRE(writer.Transfer(boxDocument()));
        REQUIRE(writer.Write(fem::geom::detail::occtFileName(file).c_str()));
    }
    const auto document = readDocument(file, CadFormat::Iges, kMillimetre, CadProgress{});
    REQUIRE(document.has_value());
    const auto shapes = freeShapes(document->document);
    REQUIRE_FALSE(shapes.empty());
    double area = 0.0;
    for (const TopoDS_Shape& shape : shapes) {
        area += areaOf(shape);
    }
    CHECK(area == Approx(2200.0).epsilon(1e-6));
}

TEST_CASE("the progress of a read goes up within its share", "[cad][step]")
{
    const TempFolder folder;
    const fs::path file = writeStepBox(folder);

    std::vector<double> seen;
    const CadProgress progress{.report = [&](double fraction) { seen.push_back(fraction); }};
    REQUIRE(readDocument(file, CadFormat::Step, kMillimetre, progress, 0.2, 0.6).has_value());
    REQUIRE_FALSE(seen.empty());
    for (std::size_t i = 0; i < seen.size(); ++i) {
        CHECK(seen[i] >= 0.2);
        CHECK(seen[i] <= 0.6);
        if (i > 0) {
            CHECK(seen[i] >= seen[i - 1]);
        }
    }
}

TEST_CASE("a stopped read gives nothing", "[cad][step]")
{
    const TempFolder folder;
    const fs::path file = writeStepBox(folder);

    // NOLINTNEXTLINE(misc-const-correctness): request_stop() is const only in libstdc++.
    std::stop_source before;
    before.request_stop();
    const auto stopped =
        readDocument(file, CadFormat::Step, kMillimetre, CadProgress{.stop = before.get_token()});
    REQUIRE_FALSE(stopped.has_value());
    CHECK(stopped.error().reason == CadReadReason::Cancelled);

    // Stopped from the first report on, as the Cancel of the dialog does.
    std::stop_source during;
    const CadProgress progress{.report = [&](double) { during.request_stop(); },
                               .stop = during.get_token()};
    const auto cancelled = readDocument(file, CadFormat::Step, kMillimetre, progress);
    REQUIRE_FALSE(cancelled.has_value());
    CHECK(cancelled.error().reason == CadReadReason::Cancelled);
}

TEST_CASE("a missing or unreadable STEP file is refused", "[cad][step]")
{
    const TempFolder folder;
    const auto missing =
        readDocument(folder / "missing.step", CadFormat::Step, kMillimetre, CadProgress{});
    REQUIRE_FALSE(missing.has_value());
    CHECK(missing.error().reason == CadReadReason::CannotOpen);

    const fs::path garbage = folder / "garbage.step";
    std::ofstream(garbage) << "ISO-10303-21;\nthis is not a STEP file\n";
    const auto corrupt = readDocument(garbage, CadFormat::Step, kMillimetre, CadProgress{});
    REQUIRE_FALSE(corrupt.has_value());
    CHECK(corrupt.error().reason == CadReadReason::Corrupt);
    CHECK_FALSE(corrupt.error().detail.empty());
}

TEST_CASE("the length unit of OpenCASCADE nearest to a drawing unit", "[cad][step]")
{
    CHECK(lengthUnitOf(1.0) == UnitsMethods_LengthUnit_Meter);
    CHECK(lengthUnitOf(1e-3) == UnitsMethods_LengthUnit_Millimeter);
    CHECK(lengthUnitOf(1e-2) == UnitsMethods_LengthUnit_Centimeter);
    CHECK(lengthUnitOf(0.0254) == UnitsMethods_LengthUnit_Inch);
    CHECK(lengthUnitOf(0.3048) == UnitsMethods_LengthUnit_Foot);
    CHECK(lengthUnitOf(0.0) == UnitsMethods_LengthUnit_Millimeter);
    CHECK(lengthUnitOf(-1.0) == UnitsMethods_LengthUnit_Millimeter);
}

TEST_CASE("every STEP and IGES fixture is read by OpenCASCADE", "[cad][fixtures]")
{
    const fs::path folder = FEMAPP_CAD_FIXTURES_DIR;
    for (const char* name : {"part_mm.step", "part_in.step", "assembly.step", "styled.step",
                             "loose_faces.step", "open_surface.step", "wires.step"}) {
        INFO(name);
        CHECK(readDocument(folder / name, CadFormat::Step, kMillimetre, CadProgress{}).has_value());
    }
    for (const char* name : {"part_mm.igs", "part_in.igs", "styled.igs", "wires.igs"}) {
        INFO(name);
        CHECK(readDocument(folder / name, CadFormat::Iges, kMillimetre, CadProgress{}).has_value());
    }
}

// --- T05 to T08: readStepIges --------------------------------------------

namespace {

constexpr double kBushingVolume = 1680.0 * std::numbers::pi; // mm3

fs::path fixture(const char* name)
{
    return fs::path(FEMAPP_CAD_FIXTURES_DIR) / name;
}

CadImport readFixture(const char* name, double unit = kMillimetre)
{
    auto imported = readStepIges(fixture(name), unit, CadProgress{});
    INFO(name);
    REQUIRE(imported.has_value());
    return std::move(*imported);
}

template <class Shape>
std::vector<Shape> shapesOf(const CadImport& imported)
{
    std::vector<Shape> shapes;
    for (const auto& entity : imported.entities) {
        if (const auto* shape = std::get_if<Shape>(&entity.shape)) {
            shapes.push_back(*shape);
        }
    }
    return shapes;
}

template <class Shape>
std::size_t countOf(const fem::geom::CadReport& report)
{
    return report.entities[EntityShape(Shape{}).index()];
}

const fem::geom::CadSkipped* skippedOf(const CadImport& imported, std::string_view type)
{
    const auto it = std::ranges::find(imported.report.skipped, type, &fem::geom::CadSkipped::type);
    return it == imported.report.skipped.end() ? nullptr : &*it;
}

fs::path writeShape(const TempFolder& folder, const char* name, const TopoDS_Shape& shape,
                    const char* part = nullptr)
{
    const occ::handle<TDocStd_Document> document = newDocument(kMillimetre);
    const TDF_Label label =
        XCAFDoc_DocumentTool::ShapeTool(document->Main())->AddShape(shape, false);
    if (part != nullptr) {
        TDataStd_Name::Set(label, TCollection_ExtendedString(part));
    }
    const fs::path file = folder / name;
    REQUIRE(writeStepDocument(document, file, CadProgress{}).has_value());
    return file;
}

} // namespace

TEST_CASE("a part is read as a valid solid in the unit of the drawing", "[cad][step][solids]")
{
    for (const char* name : {"part_mm.step", "part_mm.igs"}) {
        INFO(name);
        const CadImport imported = readFixture(name);
        const auto solids = shapesOf<SolidEntity>(imported);
        // The IGES writes the faces of the solid, which come back sewn.
        REQUIRE(solids.size() == 1);
        CHECK(fem::geom::solidSummary(solids.front()).volume ==
              Approx(kBushingVolume).epsilon(1e-6));
        CHECK(countOf<SolidEntity>(imported.report) == 1);
    }
    const CadImport metres = readFixture("part_mm.step", 1.0);
    const auto solids = shapesOf<SolidEntity>(metres);
    REQUIRE(solids.size() == 1);
    CHECK(fem::geom::solidSummary(solids.front()).volume ==
          Approx(kBushingVolume * 1e-9).epsilon(1e-6));
}

TEST_CASE("an assembly is flattened, each part in its place", "[cad][step][solids]")
{
    const CadImport imported = readFixture("assembly.step");
    const auto solids = shapesOf<SolidEntity>(imported);
    REQUIRE(solids.size() == 3);
    std::vector<Vec3> centroids;
    for (const SolidEntity& solid : solids) {
        const auto& summary = fem::geom::solidSummary(solid);
        CHECK(summary.volume == Approx(kBushingVolume).epsilon(1e-6));
        centroids.push_back(summary.centroid);
    }
    for (const Vec3& expected : {Vec3(0, 0, 10), Vec3(50, 0, 10), Vec3(0, 50, 10)}) {
        INFO(expected.transpose());
        CHECK(std::ranges::any_of(centroids,
                                  [&](const Vec3& c) { return (c - expected).norm() < 1e-6; }));
    }
}

TEST_CASE("a compound is opened into its solids", "[cad][step][solids]")
{
    const TempFolder folder;
    const BRep_Builder builder;
    TopoDS_Compound compound;
    builder.MakeCompound(compound);
    builder.Add(compound, BRepPrimAPI_MakeBox(10.0, 10.0, 10.0).Shape());
    builder.Add(compound, BRepPrimAPI_MakeBox(gp_Pnt(20, 0, 0), 5.0, 5.0, 5.0).Shape());
    const auto imported =
        readStepIges(writeShape(folder, "two.step", compound), kMillimetre, CadProgress{});
    REQUIRE(imported.has_value());
    const auto solids = shapesOf<SolidEntity>(*imported);
    REQUIRE(solids.size() == 2);
    CHECK(fem::geom::solidSummary(solids[0]).volume + fem::geom::solidSummary(solids[1]).volume ==
          Approx(1125.0).epsilon(1e-9));
}

TEST_CASE("a solid that no repair closes comes in as a surface", "[cad][step][solids]")
{
    // A MANIFOLD_SOLID_BREP whose CLOSED_SHELL has only five faces of a box.
    const auto imported = readStepIges(fs::path(FEMAPP_TEST_DATA_DIR) / "cad" / "open_solid.step",
                                       kMillimetre, CadProgress{});
    REQUIRE(imported.has_value());
    CHECK(shapesOf<SolidEntity>(*imported).empty());
    std::size_t left = 0;
    for (const auto& skipped : imported->report.skipped) {
        INFO(skipped.type);
        CHECK((skipped.reason == CadSkip::Invalid || skipped.reason == CadSkip::OpenShell));
        CHECK(skipped.names == std::vector<std::string>{"lid-less"});
        left += skipped.count;
    }
    // The reader of OpenCASCADE already gives the open shell as its faces;
    // REQ-027-07: they come in as one surface, nothing left out.
    CHECK(left == 0);
    const auto surfaces = shapesOf<fem::geom::SurfaceEntity>(*imported);
    REQUIRE(surfaces.size() == 1);
    CHECK(fem::geom::surfaceSummary(surfaces.front()).faces == 5);
}

TEST_CASE("loose faces that close a shell are sewn into a solid", "[cad][step][sewing]")
{
    const CadImport imported = readFixture("loose_faces.step");
    const auto solids = shapesOf<SolidEntity>(imported);
    REQUIRE(solids.size() == 1);
    CHECK(fem::geom::solidSummary(solids.front()).volume == Approx(6000.0).epsilon(1e-6));
    CHECK(imported.report.sewn == 1);
    CHECK(imported.report.skipped.empty());

    const CadImport iges = readFixture("styled.igs");
    const auto sewn = shapesOf<SolidEntity>(iges);
    REQUIRE(sewn.size() == 2);
    CHECK(iges.report.sewn == 2);
}

TEST_CASE("REQ-027-07: an open surface comes in as a surface, loose points stay out",
          "[cad][step][sewing]")
{
    // Feature 027: no longer left out (REQ-020-13 holds for the points).
    const CadImport open = readFixture("open_surface.step");
    const auto surfaces = shapesOf<fem::geom::SurfaceEntity>(open);
    REQUIRE(surfaces.size() == 1);
    CHECK(fem::geom::surfaceSummary(surfaces.front()).faces == 5);
    CHECK(fem::geom::surfaceSummary(surfaces.front()).area == Approx(2000.0).epsilon(1e-6));
    CHECK(countOf<fem::geom::SurfaceEntity>(open.report) == 1);
    CHECK(skippedOf(open, "face") == nullptr);

    const CadImport wires = readFixture("wires.step");
    const auto* vertices = skippedOf(wires, "vertex");
    REQUIRE(vertices != nullptr);
    CHECK(vertices->reason == CadSkip::Unsupported);
    CHECK(vertices->count == 1);
}

TEST_CASE("loose edges become curves as they are", "[cad][step][curves]")
{
    // The writers of OpenCASCADE make the offset curve a B-spline.
    const CadImport imported = readFixture("wires.step");
    using fem::geom::CircleEntity;
    using fem::geom::EllipseEntity;
    using fem::geom::LineEntity;
    using fem::geom::SplineEntity;
    const auto& report = imported.report;
    CHECK(countOf<LineEntity>(report) == 4);
    CHECK(countOf<CircleEntity>(report) == 1);
    CHECK(countOf<EllipseEntity>(report) == 1);
    CHECK(countOf<SplineEntity>(report) == 2);
    CHECK(report.approximated == 0);
    CHECK(imported.entities.size() == 8);

    const auto circles = shapesOf<CircleEntity>(imported);
    REQUIRE(circles.size() == 1);
    CHECK((circles.front().center - Vec3(20, 0, 0)).norm() < 1e-9);
    CHECK(circles.front().radius == Approx(5.0).epsilon(1e-12));

    const auto ellipses = shapesOf<EllipseEntity>(imported);
    REQUIRE(ellipses.size() == 1);
    CHECK(ellipses.front().majorAxis.norm() == Approx(6.0).epsilon(1e-12));
    CHECK(ellipses.front().ratio == Approx(0.5).epsilon(1e-12));

    const auto splines = shapesOf<SplineEntity>(imported);
    REQUIRE(splines.size() == 2);
    CHECK((splines[0].controlPoints.front() - Vec3(0, 20, 0)).norm() < 1e-9);
    CHECK((splines[1].controlPoints.back() - Vec3(30, 20, 0)).norm() < 1e-9);

    const CadImport iges = readFixture("wires.igs");
    CHECK(iges.entities.size() == 9); // the IGES keeps the offset, as a B-spline
}

TEST_CASE("an offset curve becomes a spline within the tolerance", "[cad][step][curves]")
{
    using fem::geom::SplineEntity;
    const auto imported = readStepIges(fs::path(FEMAPP_TEST_DATA_DIR) / "cad" / "offset.step",
                                       kMillimetre, CadProgress{});
    REQUIRE(imported.has_value());
    REQUIRE(imported->entities.size() == 1);
    CHECK(imported->report.approximated == 1);
    const auto& spline = std::get<SplineEntity>(imported->entities.front().shape);

    // The ends of the Bezier (20,20) (25,30) (30,20) moved by 1 in its plane.
    const Vec3 tangentStart = Vec3(5, 10, 0).normalized();
    const Vec3 tangentEnd = Vec3(5, -10, 0).normalized();
    // The side follows the reference direction; either is the offset.
    const Vec3 normalStart(tangentStart.y(), -tangentStart.x(), 0);
    const Vec3 normalEnd(tangentEnd.y(), -tangentEnd.x(), 0);
    const double tolerance = 1e-6 * 20.0;
    const double side =
        (spline.controlPoints.front() - Vec3(20, 20, 0)).dot(normalStart) > 0 ? 1 : -1;
    CHECK((spline.controlPoints.front() - (Vec3(20, 20, 0) + (side * normalStart))).norm() <
          tolerance);
    CHECK((spline.controlPoints.back() - (Vec3(30, 20, 0) + (side * normalEnd))).norm() <
          tolerance);
}

TEST_CASE("the layers and colors of the file go with the entities", "[cad][step][styles]")
{
    const Color red{.r = 255, .g = 0, .b = 0};
    const Color blue{.r = 0, .g = 0, .b = 255};
    const CadImport styled = readFixture("styled.step");
    REQUIRE(styled.layers.size() == 2);
    REQUIRE(styled.entities.size() == 2);
    for (const auto& entity : styled.entities) {
        REQUIRE(entity.layer.has_value());
        // NOLINTNEXTLINE(bugprone-unchecked-optional-access): checked by a REQUIRE.
        const std::string& layer = styled.layers[*entity.layer].name;
        const double volume = fem::geom::solidSummary(std::get<SolidEntity>(entity.shape)).volume;
        if (layer == "Walls") {
            CHECK(volume == Approx(6000.0).epsilon(1e-6));
            CHECK(entity.color == red);
        } else {
            CHECK(layer == "Columns");
            CHECK(volume == Approx(250.0 * std::numbers::pi).epsilon(1e-6));
            CHECK(entity.color == blue);
        }
    }

    const CadImport assembly = readFixture("assembly.step");
    REQUIRE(assembly.layers.size() == 1);
    CHECK(assembly.layers.front().name == "Parts");
    for (const auto& entity : assembly.entities) {
        CHECK(entity.layer == std::optional<std::size_t>(0));
        CHECK(entity.color == red);
    }

    // Without layers nor colors: the current layer and ByLayer.
    const CadImport plain = readFixture("loose_faces.step");
    REQUIRE(plain.entities.size() == 1);
    CHECK(plain.layers.empty());
    CHECK_FALSE(plain.entities.front().layer.has_value());
    CHECK_FALSE(plain.entities.front().color.has_value());
}

TEST_CASE("the unit of the file is converted to the unit of the drawing", "[cad][step][units]")
{
    for (const char* name : {"part_mm.step", "part_in.step", "part_mm.igs", "part_in.igs"}) {
        INFO(name);
        for (const double unit : {kMillimetre, 1.0, 0.0254}) {
            INFO(unit);
            const auto imported = readStepIges(fixture(name), unit, CadProgress{});
            REQUIRE(imported.has_value());
            const auto solids = shapesOf<SolidEntity>(*imported);
            REQUIRE(solids.size() == 1);
            const double scale = kMillimetre / unit;
            CHECK(fem::geom::solidSummary(solids.front()).volume ==
                  Approx(kBushingVolume * scale * scale * scale).epsilon(1e-6));
            CHECK_FALSE(imported->report.unitAssumed);
        }
    }
    CHECK(readFixture("part_mm.step").report.fileUnit == Approx(1e-3).epsilon(1e-12));
    CHECK(readFixture("part_in.step").report.fileUnit == Approx(0.0254).epsilon(1e-12));
    CHECK(readFixture("part_mm.igs").report.fileUnit == Approx(1e-3).epsilon(1e-12));
    CHECK(readFixture("part_in.igs").report.fileUnit == Approx(0.0254).epsilon(1e-12));
}

TEST_CASE("an import stopped in the middle gives nothing", "[cad][step][progress]")
{
    std::stop_source stop;
    std::vector<double> seen;
    const CadProgress progress{.report =
                                   [&](double fraction) {
                                       seen.push_back(fraction);
                                       if (fraction > 0.6) {
                                           stop.request_stop();
                                       }
                                   },
                               .stop = stop.get_token()};
    const auto imported = readStepIges(fixture("assembly.step"), kMillimetre, progress);
    REQUIRE_FALSE(imported.has_value());
    CHECK(imported.error().reason == CadReadReason::Cancelled);
    CHECK(std::ranges::any_of(seen, [](double f) { return f > 0.6; }));

    // Not stopped: the progress ends at 1.
    std::vector<double> all;
    const auto whole = readStepIges(fixture("assembly.step"), kMillimetre,
                                    CadProgress{.report = [&](double f) { all.push_back(f); }});
    REQUIRE(whole.has_value());
    REQUIRE_FALSE(all.empty());
    CHECK(all.back() == Approx(1.0));
    CHECK(std::ranges::is_sorted(all));
}

TEST_CASE("the parts read in parallel are the parts read one by one", "[cad][step][progress]")
{
    const auto summaries = [](const CadImport& imported) {
        std::vector<std::pair<double, Vec3>> out;
        for (const SolidEntity& solid : shapesOf<SolidEntity>(imported)) {
            const auto& summary = fem::geom::solidSummary(solid);
            out.emplace_back(summary.volume, summary.centroid);
        }
        return out;
    };
    const CadImport parallel = readFixture("assembly.step");
    CadImport serial;
    tbb::task_arena(1).execute([&] { serial = readFixture("assembly.step"); });
    const auto a = summaries(parallel);
    const auto b = summaries(serial);
    REQUIRE(a.size() == b.size());
    for (std::size_t i = 0; i < a.size(); ++i) {
        CHECK(a[i].first == Approx(b[i].first).epsilon(1e-12));
        CHECK((a[i].second - b[i].second).norm() < 1e-9);
    }
    CHECK(parallel.report.skipped == serial.report.skipped);
}

TEST_CASE("bad STEP and IGES files are refused with the reason", "[cad][step][bad]")
{
    const TempFolder folder;
    const auto missing = readStepIges(folder / "missing.step", kMillimetre, CadProgress{});
    REQUIRE_FALSE(missing.has_value());
    CHECK(missing.error().reason == CadReadReason::CannotOpen);

    const auto truncated = readStepIges(fixture("truncated.step"), kMillimetre, CadProgress{});
    REQUIRE_FALSE(truncated.has_value());
    CHECK(truncated.error().reason == CadReadReason::Corrupt);
    CHECK_FALSE(truncated.error().detail.empty());

    const fs::path garbage = folder / "garbage.step";
    std::ofstream(garbage) << "ISO-10303-21;\nHEADER;\nnot really\n";
    const auto corrupt = readStepIges(garbage, kMillimetre, CadProgress{});
    REQUIRE_FALSE(corrupt.has_value());
    CHECK(corrupt.error().reason == CadReadReason::Corrupt);

    const fs::path text = folder / "notes.step";
    std::ofstream(text) << "some notes, not a CAD file\n";
    const auto wrong = readStepIges(text, kMillimetre, CadProgress{});
    REQUIRE_FALSE(wrong.has_value());
    CHECK(wrong.error().reason == CadReadReason::WrongFormat);

    const fs::path dxf = folder / "plan.dxf";
    std::ofstream(dxf) << "0\nSECTION\n2\nENTITIES\n0\nENDSEC\n0\nEOF\n";
    const auto other = readStepIges(dxf, kMillimetre, CadProgress{});
    REQUIRE_FALSE(other.has_value());
    CHECK(other.error().reason == CadReadReason::WrongFormat);

    // The IGES of the part cut in half.
    const fs::path half = folder / "half.igs";
    {
        std::ifstream in(fixture("part_mm.igs"), std::ios::binary);
        const std::string all{std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>()};
        std::ofstream(half, std::ios::binary) << all.substr(0, all.size() / 2);
    }
    const auto cut = readStepIges(half, kMillimetre, CadProgress{});
    if (cut.has_value()) {
        // The reader of OpenCASCADE may keep what it could read: nothing whole.
        CHECK(shapesOf<SolidEntity>(*cut).empty());
    } else {
        CHECK(cut.error().reason == CadReadReason::Corrupt);
    }
}

// --- T11: writeStep ---------------------------------------------------------

namespace {

using fem::geom::Drawing;
using fem::geom::DrawingEdit;
using fem::geom::Entity;
using fem::geom::EntityId;
using fem::geom::LayerId;

// NOLINTNEXTLINE(bugprone-exception-escape): moving the drawing can only fail to allocate.
struct ExportDrawing
{
    Drawing drawing;
    std::vector<EntityId>
        ids; // box, region, line, circle, arc, ellipse, spline, polyline, point, dimension
};

ExportDrawing exportDrawing()
{
    using namespace fem::geom;
    ExportDrawing out;
    Drawing& drawing = out.drawing;
    DrawingEdit layer = addLayer(drawing, "Beams", Color{.r = 0, .g = 255, .b = 0}).value();
    drawing.apply(layer);
    const LayerId beams = layer.layersAdded.front().id;

    RegionEntity square{.normal = Vec3::UnitZ(), .loops = {}};
    square.loops.push_back(
        {RegionEdge{.shape = LineEntity{.start = Vec3(0, 0, 0), .end = Vec3(4, 0, 0)}},
         RegionEdge{.shape = LineEntity{.start = Vec3(4, 0, 0), .end = Vec3(4, 4, 0)}},
         RegionEdge{.shape = LineEntity{.start = Vec3(4, 4, 0), .end = Vec3(0, 4, 0)}},
         RegionEdge{.shape = LineEntity{.start = Vec3(0, 4, 0), .end = Vec3(0, 0, 0)}}});
    SplineEntity spline{.degree = 2,
                        .controlPoints = {Vec3(0, 10, 0), Vec3(5, 15, 0), Vec3(10, 10, 0)},
                        .knots = {0, 0, 0, 1, 1, 1}};
    const std::vector<EntityShape> shapes{
        makeBox(WorkPlane{}, Vec3(20, 0, 0), Vec3(10, 20, 30), 1e-9).value(),
        square,
        LineEntity{.start = Vec3(0, -5, 0), .end = Vec3(10, -5, 0)},
        CircleEntity{.center = Vec3(50, 0, 0), .radius = 3.0},
        ArcEntity{.center = Vec3(60, 0, 0), .radius = 2.0, .startAngle = 0.0, .endAngle = 1.5},
        EllipseEntity{.center = Vec3(70, 0, 0), .majorAxis = Vec3(4, 0, 0), .ratio = 0.5},
        spline,
        PolylineEntity{.vertices = {Vec3(0, 20, 0), Vec3(5, 20, 0), Vec3(5, 25, 0)},
                       .bulges = {0.0, 0.5, 0.0}},
        PointEntity{.position = Vec3(1, 2, 3)},
        DimensionEntity{.kind = DimensionKind::Aligned,
                        .origins = {Vec3(0, 0, 0), Vec3(10, 0, 0)},
                        .line = Vec3(5, 2, 0)},
    };
    DrawingEdit edit;
    for (std::size_t i = 0; i < shapes.size(); ++i) {
        Entity entity{.id = drawing.nextId(), .shape = shapes[i]};
        if (i == 0) {
            entity.color = Color{.r = 255, .g = 0, .b = 0};
        }
        if (i == 2) {
            entity.layer = beams;
        }
        out.ids.push_back(entity.id);
        edit.added.push_back(std::move(entity));
    }
    drawing.apply(edit);
    return out;
}

} // namespace

TEST_CASE("a drawing written to STEP is read back the same", "[cad][step][write]")
{
    using fem::geom::CircleEntity;
    using fem::geom::LineEntity;
    const ExportDrawing source = exportDrawing();
    const TempFolder folder;
    const fs::path file = folder / "drawing.step";
    const auto all = fem::geom::exportedEntities(source.drawing, {});
    const auto written =
        fem::geom::writeStep(source.drawing, all, file, kMillimetre, CadProgress{});
    REQUIRE(written.has_value());
    CHECK(countOf<SolidEntity>(*written) == 1);
    CHECK(countOf<fem::geom::DimensionEntity>(*written) == 0);
    REQUIRE(written->skipped.size() == 1);
    CHECK(written->skipped.front().type == "dimension");
    CHECK_FALSE(fs::exists(folder / "drawing.step.tmp"));

    const auto back = readStepIges(file, kMillimetre, CadProgress{});
    REQUIRE(back.has_value());
    const auto solids = shapesOf<SolidEntity>(*back);
    REQUIRE(solids.size() == 1);
    const auto& summary = fem::geom::solidSummary(solids.front());
    CHECK(summary.volume == Approx(6000.0).epsilon(1e-6));
    CHECK(summary.area == Approx(2200.0).epsilon(1e-6));
    CHECK((summary.centroid - Vec3(25, 10, 15)).norm() < 1e-6);

    // The line and the straight piece of the polyline; its arc and the arc;
    // the circle, the ellipse, the spline.
    CHECK(countOf<LineEntity>(back->report) == 2);
    CHECK(countOf<CircleEntity>(back->report) == 1);
    CHECK(countOf<fem::geom::ArcEntity>(back->report) == 2);
    CHECK(countOf<fem::geom::EllipseEntity>(back->report) == 1);
    CHECK(countOf<fem::geom::SplineEntity>(back->report) == 1);
    // The face of the region comes back as a surface (REQ-027-07), the point
    // as a vertex, left out.
    CHECK(skippedOf(*back, "face") == nullptr);
    CHECK(countOf<fem::geom::SurfaceEntity>(back->report) == 1);
    CHECK(skippedOf(*back, "vertex") != nullptr);

    // The colors and the layers.
    for (const auto& entity : back->entities) {
        INFO(entity.shape.index());
        REQUIRE(entity.layer.has_value());
        // NOLINTNEXTLINE(bugprone-unchecked-optional-access): checked by a REQUIRE.
        const std::string& layer = back->layers[*entity.layer].name;
        if (std::holds_alternative<SolidEntity>(entity.shape)) {
            CHECK(entity.color == Color{.r = 255, .g = 0, .b = 0});
            CHECK(layer == "0");
        }
        if (const auto* line = std::get_if<LineEntity>(&entity.shape);
            line != nullptr && line->start.y() == Approx(-5.0)) {
            CHECK(layer == "Beams");
            CHECK(entity.color == Color{.r = 0, .g = 255, .b = 0});
        }
    }

    // The region as a planar face of its area, in the file.
    const auto document = readDocument(file, CadFormat::Step, kMillimetre, CadProgress{});
    REQUIRE(document.has_value());
    double faceArea = 0.0;
    for (const TopoDS_Shape& shape : freeShapes(document->document)) {
        for (TopExp_Explorer it(shape, TopAbs_FACE, TopAbs_SOLID); it.More(); it.Next()) {
            faceArea += areaOf(it.Current());
        }
    }
    CHECK(faceArea == Approx(16.0).epsilon(1e-9));
}

TEST_CASE("only the selection is written, and nothing is no file", "[cad][step][write]")
{
    const ExportDrawing source = exportDrawing();
    const TempFolder folder;
    const std::array<EntityId, 1> box{source.ids[0]};
    const auto chosen = fem::geom::exportedEntities(source.drawing, box);
    const fs::path file = folder / "box.step";
    const auto written = fem::geom::writeStep(source.drawing, chosen, file, 1.0, CadProgress{});
    REQUIRE(written.has_value());
    const auto back = readStepIges(file, 1.0, CadProgress{});
    REQUIRE(back.has_value());
    REQUIRE(back->entities.size() == 1);
    // Written in metres, read in metres: the same numbers.
    CHECK(fem::geom::solidSummary(std::get<SolidEntity>(back->entities.front().shape)).volume ==
          Approx(6000.0).epsilon(1e-6));

    const fs::path none = folder / "none.step";
    const auto nothing = fem::geom::writeStep(source.drawing, {}, none, 1.0, CadProgress{});
    REQUIRE_FALSE(nothing.has_value());
    CHECK(nothing.error().reason == fem::geom::CadWriteReason::Nothing);
    CHECK_FALSE(fs::exists(none));

    const std::array<EntityId, 1> dimension{source.ids[9]};
    const auto dims = fem::geom::exportedEntities(source.drawing, dimension);
    const auto onlyDims = fem::geom::writeStep(source.drawing, dims, none, 1.0, CadProgress{});
    REQUIRE_FALSE(onlyDims.has_value());
    CHECK(onlyDims.error().reason == fem::geom::CadWriteReason::Nothing);
    CHECK_FALSE(fs::exists(none));
}

TEST_CASE("a write that fails or is stopped leaves the file before", "[cad][step][write]")
{
    const ExportDrawing source = exportDrawing();
    const auto all = fem::geom::exportedEntities(source.drawing, {});
    const TempFolder folder;

    const auto nowhere = fem::geom::writeStep(source.drawing, all, folder / "no" / "such.step",
                                              kMillimetre, CadProgress{});
    REQUIRE_FALSE(nowhere.has_value());
    CHECK(nowhere.error().reason == fem::geom::CadWriteReason::CannotWrite);

    const fs::path file = folder / "kept.step";
    std::ofstream(file) << "before";
    // NOLINTNEXTLINE(misc-const-correctness): request_stop() is const only in libstdc++.
    std::stop_source stop;
    stop.request_stop();
    const auto stopped = fem::geom::writeStep(source.drawing, all, file, kMillimetre,
                                              CadProgress{.stop = stop.get_token()});
    REQUIRE_FALSE(stopped.has_value());
    CHECK(stopped.error().reason == fem::geom::CadWriteReason::Cancelled);
    CHECK_FALSE(fs::exists(folder / "kept.step.tmp"));
    std::ifstream in(file);
    std::string kept;
    std::getline(in, kept);
    CHECK(kept == "before");
}

TEST_CASE("REQ-027-07: a surface is written to STEP as an open shell and read back",
          "[cad][step][write]")
{
    using fem::geom::LineEntity;
    using fem::geom::SurfaceEntity;
    using fem::geom::SurfaceProfile;
    // An L of two walls: one surface of two faces.
    const SurfaceProfile chain{.pieces = {LineEntity{.start = Vec3(0, 0, 0), .end = Vec3(4, 0, 0)},
                                          LineEntity{.start = Vec3(4, 0, 0), .end = Vec3(4, 3, 0)}},
                               .closed = false};
    const auto made = fem::geom::extrudeSurface(chain, Vec3(0, 0, 2), 1e-9);
    REQUIRE(made.has_value());
    fem::geom::Drawing drawing;
    const fem::geom::Entity entity{.id = drawing.nextId(),
                                   .shape = *made,
                                   .layer = drawing.currentLayer(),
                                   .color = Color{.r = 0, .g = 0, .b = 255}};
    drawing.apply({.removed = {}, .added = {entity}});

    const TempFolder folder;
    const fs::path file = folder / "surface.step";
    const auto all = fem::geom::exportedEntities(drawing, {});
    const auto written = fem::geom::writeStep(drawing, all, file, kMillimetre, CadProgress{});
    REQUIRE(written.has_value());
    CHECK(countOf<SurfaceEntity>(*written) == 1);

    const auto back = readStepIges(file, kMillimetre, CadProgress{});
    REQUIRE(back.has_value());
    const auto surfaces = shapesOf<SurfaceEntity>(*back);
    REQUIRE(surfaces.size() == 1);
    CHECK(shapesOf<SolidEntity>(*back).empty());
    CHECK(fem::geom::surfaceSummary(surfaces.front()).faces == 2);
    CHECK(fem::geom::surfaceSummary(surfaces.front()).area == Approx(14.0).epsilon(1e-9));
    REQUIRE(back->entities.size() == 1);
    CHECK(back->entities.front().color == Color{.r = 0, .g = 0, .b = 255});
    REQUIRE(back->entities.front().layer.has_value());
    // NOLINTNEXTLINE(bugprone-unchecked-optional-access): checked by a REQUIRE.
    CHECK(back->layers[*back->entities.front().layer].name == "0");
}
