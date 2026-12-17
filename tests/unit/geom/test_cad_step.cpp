#include "detail/occt_exchange.hpp"

#include <fem/geom/cad_exchange.hpp>

#include <BRepGProp.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <GProp_GProps.hxx>
#include <IGESCAFControl_Writer.hxx>
#include <IGESControl_Controller.hxx>
#include <Interface_Static.hxx>
#include <NCollection_Sequence.hxx>
#include <TDF_Label.hxx>
#include <TopoDS_Shape.hxx>
#include <XCAFDoc_DocumentTool.hxx>
#include <XCAFDoc_ShapeTool.hxx>
#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <filesystem>
#include <fstream>
#include <mutex>
#include <random>
#include <stop_token>
#include <string>
#include <vector>

// Feature 020, T03 (design §5.2, §5.3, §10; REQ-020-06, 26): the XCAF
// documents of STEP and IGES, written and read back through OpenCASCADE,
// the progress and the stop.

namespace {

namespace fs = std::filesystem;
using Catch::Approx;
using fem::geom::CadFormat;
using fem::geom::CadProgress;
using fem::geom::CadReadReason;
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
    const auto shapes = freeShapes(*millimetres);
    REQUIRE(shapes.size() == 1);
    CHECK(volumeOf(shapes.front()) == Approx(6000.0).epsilon(1e-6));

    const auto metres = readDocument(file, CadFormat::Step, 1.0, CadProgress{});
    REQUIRE(metres.has_value());
    const auto inMetres = freeShapes(*metres);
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
    const auto shapes = freeShapes(*document);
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
