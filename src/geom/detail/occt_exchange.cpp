#include "detail/occt_exchange.hpp"

#include "detail/occt_bridge.hpp"
#include "detail/occt_progress.hpp"
#include "detail/solid_shape.hpp"

#include <fem/geom/modify.hpp>
#include <fem/geom/region.hpp>

#include <Quantity_Color.hxx>

#include <BRepBndLib.hxx>
#include <BRepBuilderAPI_Copy.hxx>
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeSolid.hxx>
#include <BRepBuilderAPI_MakeVertex.hxx>
#include <BRepBuilderAPI_MakeWire.hxx>
#include <BRepBuilderAPI_Sewing.hxx>
#include <BRepBuilderAPI_Transform.hxx>
#include <BRepGProp.hxx>
#include <BRep_Builder.hxx>
#include <BRep_Tool.hxx>
#include <Bnd_Box.hxx>
#include <DESTEP_Parameters.hxx>
#include <GProp_GProps.hxx>
#include <GeomAdaptor_Curve.hxx>
#include <GeomConvert_ApproxCurve.hxx>
#include <Geom_BSplineCurve.hxx>
#include <Geom_Curve.hxx>
#include <Geom_TrimmedCurve.hxx>
#include <IFSelect_ReturnStatus.hxx>
#include <IGESCAFControl_Reader.hxx>
#include <IGESControl_Controller.hxx>
#include <IGESData_IGESModel.hxx>
#include <Message_ProgressRange.hxx>
#include <NCollection_HSequence.hxx>
#include <NCollection_Sequence.hxx>
#include <Precision.hxx>
#include <STEPCAFControl_Controller.hxx>
#include <STEPCAFControl_Reader.hxx>
#include <STEPCAFControl_Writer.hxx>
#include <STEPControl_Reader.hxx>
#include <ShapeExtend_Status.hxx>
#include <ShapeFix_Shape.hxx>
#include <ShapeFix_Solid.hxx>
#include <Standard_Failure.hxx>
#include <TCollection_AsciiString.hxx>
#include <TCollection_ExtendedString.hxx>
#include <TDF_Label.hxx>
#include <TDataStd_Name.hxx>
#include <TopExp_Explorer.hxx>
#include <TopLoc_Location.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Compound.hxx>
#include <TopoDS_Edge.hxx>
#include <TopoDS_Shell.hxx>
#include <XCAFDoc_ColorTool.hxx>
#include <XCAFDoc_DocumentTool.hxx>
#include <XCAFDoc_LayerTool.hxx>
#include <XCAFDoc_ShapeTool.hxx>
#include <tbb/blocked_range.h>
#include <tbb/parallel_for.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <memory>
#include <mutex>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <system_error>
#include <type_traits>
#include <utility>
#include <variant>
#include <vector>

// Feature 020 (design §5.2, §5.3, §10; ADR 0019): the XCAF documents of the
// STEP and IGES exchange.

namespace fem::geom::detail {

namespace {

// The controllers set up the static settings of the readers and writers;
// called under exchangeMutex(), once.
void initControllers()
{
    static const bool done = [] {
        STEPCAFControl_Controller::Init();
        IGESControl_Controller::Init();
        return true;
    }();
    (void)done;
}

[[nodiscard]] std::string failureText(const Standard_Failure& failure)
{
    const char* message = failure.what();
    return message != nullptr && *message != '\0' ? std::string(message)
                                                  : std::string(failure.ExceptionType());
}

[[nodiscard]] std::string statusText(IFSelect_ReturnStatus status)
{
    switch (status) {
    case IFSelect_RetVoid:
        return "no data in the file";
    case IFSelect_RetError:
        return "the file has errors";
    case IFSelect_RetFail:
        return "the file could not be read";
    case IFSelect_RetStop:
        return "the reading stopped";
    case IFSelect_RetDone:
        break;
    }
    return "the file could not be transferred";
}

[[nodiscard]] tl::unexpected<CadReadError> readError(CadReadReason reason, std::string detail = {})
{
    return tl::unexpected(CadReadError{.reason = reason, .detail = std::move(detail)});
}

} // namespace

std::mutex& exchangeMutex()
{
    static std::mutex mutex;
    return mutex;
}

UnitsMethods_LengthUnit lengthUnitOf(double unit)
{
    struct Known
    {
        UnitsMethods_LengthUnit unit;
        double metres;
    };
    static constexpr std::array kKnown{
        Known{.unit = UnitsMethods_LengthUnit_Meter, .metres = 1.0},
        Known{.unit = UnitsMethods_LengthUnit_Millimeter, .metres = 1e-3},
        Known{.unit = UnitsMethods_LengthUnit_Centimeter, .metres = 1e-2},
        Known{.unit = UnitsMethods_LengthUnit_Inch, .metres = 0.0254},
        Known{.unit = UnitsMethods_LengthUnit_Foot, .metres = 0.3048},
        Known{.unit = UnitsMethods_LengthUnit_Kilometer, .metres = 1e3},
        Known{.unit = UnitsMethods_LengthUnit_Mil, .metres = 2.54e-5},
        Known{.unit = UnitsMethods_LengthUnit_Micron, .metres = 1e-6},
        Known{.unit = UnitsMethods_LengthUnit_Microinch, .metres = 2.54e-8},
    };
    UnitsMethods_LengthUnit best = UnitsMethods_LengthUnit_Millimeter;
    double nearest = HUGE_VAL;
    if (unit > 0.0 && std::isfinite(unit)) {
        for (const Known& known : kKnown) {
            const double distance = std::abs(std::log(unit / known.metres));
            if (distance < nearest) {
                nearest = distance;
                best = known.unit;
            }
        }
    }
    return best;
}

occ::handle<TDocStd_Document> newDocument(double unit)
{
    occ::handle<TDocStd_Document> document = new TDocStd_Document("BinXCAF");
    XCAFDoc_DocumentTool::Set(document->Main());
    XCAFDoc_DocumentTool::SetLengthUnit(document, unit);
    return document;
}

std::string occtFileName(const std::filesystem::path& file)
{
    const std::u8string name = file.u8string();
    return {name.begin(), name.end()};
}

std::optional<double> stepUnitInMetres(std::string_view name)
{
    struct Known
    {
        std::string_view name;
        double metres;
    };
    static constexpr std::array kKnown{
        Known{.name = "metre", .metres = 1.0},       Known{.name = "meter", .metres = 1.0},
        Known{.name = "millimetre", .metres = 1e-3}, Known{.name = "millimeter", .metres = 1e-3},
        Known{.name = "centimetre", .metres = 1e-2}, Known{.name = "centimeter", .metres = 1e-2},
        Known{.name = "kilometre", .metres = 1e3},   Known{.name = "kilometer", .metres = 1e3},
        Known{.name = "micrometre", .metres = 1e-6}, Known{.name = "micrometer", .metres = 1e-6},
        Known{.name = "micron", .metres = 1e-6},     Known{.name = "inch", .metres = 0.0254},
        Known{.name = "foot", .metres = 0.3048},     Known{.name = "feet", .metres = 0.3048},
        Known{.name = "mile", .metres = 1609.344},
    };
    std::string lower(name);
    for (char& c : lower) {
        c = c >= 'A' && c <= 'Z' ? static_cast<char>(c - 'A' + 'a') : c;
    }
    for (const Known& known : kKnown) {
        if (lower == known.name) {
            return known.metres;
        }
    }
    return std::nullopt;
}

tl::expected<ReadDocument, CadReadError> readDocument(const std::filesystem::path& file,
                                                      CadFormat format, double unit,
                                                      const CadProgress& progress, double from,
                                                      double to)
{
    std::error_code error;
    if (!std::filesystem::is_regular_file(file, error)) {
        return readError(CadReadReason::CannotOpen, occtFileName(file));
    }
    if (format == CadFormat::Dxf) {
        return readError(CadReadReason::WrongFormat);
    }
    const std::scoped_lock lock(exchangeMutex());
    initControllers();
    try {
        ReadDocument read{.document = newDocument(unit), .fileUnit = std::nullopt};
        const occ::handle<TDocStd_Document>& document = read.document;
        const occ::handle<OcctProgress> indicator = new OcctProgress(progress, from, to);
        const std::string name = occtFileName(file);
        bool transferred = false;
        if (format == CadFormat::Step) {
            STEPCAFControl_Reader reader;
            reader.SetColorMode(true);
            reader.SetNameMode(true);
            reader.SetLayerMode(true);
            const IFSelect_ReturnStatus status = reader.ReadFile(name.c_str(), DESTEP_Parameters{});
            if (status != IFSelect_RetDone) {
                return readError(CadReadReason::Corrupt, statusText(status));
            }
            NCollection_Sequence<TCollection_AsciiString> lengths;
            NCollection_Sequence<TCollection_AsciiString> angles;
            NCollection_Sequence<TCollection_AsciiString> solidAngles;
            reader.ChangeReader().FileUnits(lengths, angles, solidAngles);
            if (!lengths.IsEmpty()) {
                read.fileUnit = stepUnitInMetres(lengths.First().ToCString());
            }
            transferred = reader.Transfer(document, indicator->Start());
        } else {
            IGESCAFControl_Reader reader;
            reader.SetColorMode(true);
            reader.SetNameMode(true);
            reader.SetLayerMode(true);
            const IFSelect_ReturnStatus status = reader.ReadFile(name.c_str());
            if (status != IFSelect_RetDone) {
                return readError(CadReadReason::Corrupt, statusText(status));
            }
            // The unit flag of the global section (IGES 5.3, 2.2.4.3).
            static constexpr std::array kIgesUnits{0.0, 0.0254, 1e-3,    0.0,  0.3048, 1609.344,
                                                   1.0, 1e3,    2.54e-5, 1e-6, 1e-2,   2.54e-8};
            const int flag = reader.IGESModel()->GlobalSection().UnitFlag();
            if (flag > 0 && static_cast<std::size_t>(flag) < kIgesUnits.size() &&
                kIgesUnits[static_cast<std::size_t>(flag)] > 0.0) {
                read.fileUnit = kIgesUnits[static_cast<std::size_t>(flag)];
            }
            transferred = reader.Transfer(document, indicator->Start());
        }
        if (progress.stopped()) {
            return readError(CadReadReason::Cancelled);
        }
        if (!transferred) {
            return readError(CadReadReason::Corrupt, "the file could not be transferred");
        }
        return read;
    } catch (const Standard_Failure& failure) {
        if (progress.stopped()) {
            return readError(CadReadReason::Cancelled);
        }
        return readError(CadReadReason::Corrupt, failureText(failure));
    }
}

tl::expected<void, CadWriteError> writeStepDocument(const occ::handle<TDocStd_Document>& document,
                                                    const std::filesystem::path& file,
                                                    const CadProgress& progress, double from,
                                                    double to)
{
    const std::scoped_lock lock(exchangeMutex());
    initControllers();
    try {
        double unit = 1e-3;
        XCAFDoc_DocumentTool::GetLengthUnit(document, unit);
        DESTEP_Parameters parameters;
        parameters.WriteSchema = DESTEP_Parameters::WriteMode_StepSchema_AP214IS;
        parameters.WriteUnit = lengthUnitOf(unit);
        const occ::handle<OcctProgress> indicator = new OcctProgress(progress, from, to);
        STEPCAFControl_Writer writer;
        writer.SetColorMode(true);
        writer.SetNameMode(true);
        writer.SetLayerMode(true);
        const std::string name = occtFileName(file);
        const bool written = writer.Perform(document, name.c_str(), parameters, indicator->Start());
        if (progress.stopped()) {
            return tl::unexpected(CadWriteError{.reason = CadWriteReason::Cancelled});
        }
        if (!written) {
            return tl::unexpected(
                CadWriteError{.reason = CadWriteReason::CannotWrite, .detail = name});
        }
        return {};
    } catch (const Standard_Failure& failure) {
        return tl::unexpected(CadWriteError{.reason = CadWriteReason::Failed,
                                            .detail = detail::failureText(failure)});
    }
}

} // namespace fem::geom::detail

namespace fem::geom {

namespace {

using detail::occtFileName;

// The XCAF labels from the free shape down to a leaf: the components and
// the parts they refer to, in that order.
struct Leaf
{
    TopoDS_Shape shape;            // placed: the locations of the assemblies applied
    std::vector<TDF_Label> labels; // from the leaf up to the free shape
};

[[nodiscard]] std::string textOf(const TCollection_ExtendedString& text)
{
    const TCollection_AsciiString utf8(text);
    return {utf8.ToCString(), static_cast<std::size_t>(utf8.Length())};
}

// The leaves under `label`, placed by `location`.
void collectLeaves(const occ::handle<XCAFDoc_ShapeTool>& tool, const TDF_Label& label,
                   const TopLoc_Location& location, std::vector<TDF_Label> path,
                   std::vector<Leaf>& leaves)
{
    path.insert(path.begin(), label);
    if (XCAFDoc_ShapeTool::IsAssembly(label)) {
        NCollection_Sequence<TDF_Label> components;
        XCAFDoc_ShapeTool::GetComponents(label, components);
        for (const TDF_Label& component : components) {
            TDF_Label part;
            if (!XCAFDoc_ShapeTool::GetReferredShape(component, part)) {
                continue;
            }
            std::vector<TDF_Label> below = path;
            below.insert(below.begin(), component);
            collectLeaves(tool, part, location * XCAFDoc_ShapeTool::GetLocation(component),
                          std::move(below), leaves);
        }
        return;
    }
    TopoDS_Shape shape = XCAFDoc_ShapeTool::GetShape(label);
    if (shape.IsNull()) {
        return;
    }
    if (!location.IsIdentity()) {
        shape = shape.Moved(location);
    }
    leaves.push_back(Leaf{.shape = shape, .labels = std::move(path)});
}

[[nodiscard]] std::string nameOf(std::span<const TDF_Label> labels)
{
    // The part first (the name of what is repeated), then the component.
    for (const TDF_Label& label : labels) {
        if (XCAFDoc_ShapeTool::IsComponent(label)) {
            continue;
        }
        occ::handle<TDataStd_Name> name;
        if (label.FindAttribute(TDataStd_Name::GetID(), name)) {
            return textOf(name->Get());
        }
    }
    for (const TDF_Label& label : labels) {
        occ::handle<TDataStd_Name> name;
        if (label.FindAttribute(TDataStd_Name::GetID(), name)) {
            return textOf(name->Get());
        }
    }
    return {};
}

[[nodiscard]] Color colorOf(const Quantity_Color& color)
{
    double r = 0.0;
    double g = 0.0;
    double b = 0.0;
    color.Values(r, g, b, Quantity_TOC_sRGB);
    const auto byte = [](double v) {
        return static_cast<std::uint8_t>(std::lround(std::clamp(v, 0.0, 1.0) * 255.0));
    };
    return Color{.r = byte(r), .g = byte(g), .b = byte(b)};
}

// The color nearest the leaf: of its surfaces for a solid, of its curves
// for a curve, then the generic one.
[[nodiscard]] std::optional<Color> colorOf(const occ::handle<XCAFDoc_ColorTool>& tool,
                                           std::span<const TDF_Label> labels, bool curve)
{
    const std::array order =
        curve ? std::array{XCAFDoc_ColorCurv, XCAFDoc_ColorGen, XCAFDoc_ColorSurf}
              : std::array{XCAFDoc_ColorSurf, XCAFDoc_ColorGen, XCAFDoc_ColorCurv};
    for (const TDF_Label& label : labels) {
        for (const XCAFDoc_ColorType type : order) {
            Quantity_Color color;
            if (tool->GetColor(label, type, color)) {
                return colorOf(color);
            }
        }
    }
    return std::nullopt;
}

[[nodiscard]] std::optional<std::string> layerOf(const occ::handle<XCAFDoc_LayerTool>& tool,
                                                 std::span<const TDF_Label> labels)
{
    for (const TDF_Label& label : labels) {
        const occ::handle<NCollection_HSequence<TCollection_ExtendedString>> layers =
            tool->GetLayers(label);
        if (!layers.IsNull() && !layers->IsEmpty()) {
            return textOf(layers->First());
        }
    }
    return std::nullopt;
}

[[nodiscard]] double diagonalOf(const TopoDS_Shape& shape)
{
    Bnd_Box box;
    BRepBndLib::Add(shape, box);
    if (box.IsVoid()) {
        return 0.0;
    }
    return std::sqrt(box.SquareExtent());
}

[[nodiscard]] double volumeOf(const TopoDS_Shape& shape)
{
    GProp_GProps properties;
    BRepGProp::VolumeProperties(shape, properties);
    return properties.Mass();
}

// What a leaf gives: its entities in the order of the file, and the counts.
struct LeafResult
{
    std::vector<CadEntity> entities;
    CadReport report;
};

// REQ-020-09, 10, 11 (design §5.2 step 4): repaired, then checked.
void addSolid(const TopoDS_Shape& solid, double diagonal, const std::string& name, LeafResult& out)
{
    try {
        ShapeFix_Shape fix(solid);
        fix.SetMaxTolerance(std::max(1e-3 * diagonal, Precision::Confusion()));
        fix.Perform();
        const bool repaired = fix.Status(ShapeExtend_DONE);
        const TopoDS_Shape fixed = fix.Shape();
        auto entity = detail::solidOf(fixed);
        if (entity && volumeOf(entity->shape->solid()) > 0.0) {
            out.report.repaired += repaired ? 1 : 0;
            out.entities.push_back(CadEntity{.shape = std::move(*entity)});
            return;
        }
    } catch (const Standard_Failure&) {
        out.report.skip("solid", CadSkip::Invalid, 1, name);
        return;
    }
    out.report.skip("solid", CadSkip::Invalid, 1, name);
}

// REQ-020-10, 13 (design §5.2 step 5): the faces sewn at `tolerance`; the
// closed shells made solids into `solids`; REQ-027-07: the open shells and
// the free faces left into `open`. Returns how many faces are not in a solid.
std::size_t sewFaces(std::span<const TopoDS_Shape> faces, double tolerance,
                     std::vector<TopoDS_Shape>& solids, std::vector<TopoDS_Shape>& open)
{
    BRepBuilderAPI_Sewing sewing(tolerance);
    for (const TopoDS_Shape& face : faces) {
        sewing.Add(face);
    }
    sewing.Perform();
    const TopoDS_Shape sewn = sewing.SewedShape();
    std::size_t left = 0;
    for (TopExp_Explorer shell(sewn, TopAbs_SHELL); shell.More(); shell.Next()) {
        std::size_t count = 0;
        for (TopExp_Explorer face(shell.Current(), TopAbs_FACE); face.More(); face.Next()) {
            ++count;
        }
        bool closed = false;
        if (BRep_Tool::IsClosed(shell.Current())) {
            BRepBuilderAPI_MakeSolid make(TopoDS::Shell(shell.Current()));
            if (make.IsDone()) {
                ShapeFix_Solid fix(make.Solid());
                fix.Perform();
                if (auto solid = detail::solidOf(fix.Solid())) {
                    solids.push_back(solid->shape->solid());
                    closed = true;
                }
            }
        }
        if (!closed) {
            left += count;
            open.push_back(shell.Current());
        }
    }
    for (TopExp_Explorer face(sewn, TopAbs_FACE, TopAbs_SHELL); face.More(); face.Next()) {
        ++left;
        open.push_back(face.Current());
    }
    return left;
}

void addSewn(std::span<const TopoDS_Shape> faces, double diagonal, const std::string& name,
             LeafResult& out)
{
    if (faces.empty()) {
        return;
    }
    try {
        std::vector<TopoDS_Shape> solids;
        std::vector<TopoDS_Shape> open;
        const std::size_t left =
            sewFaces(faces, std::max(1e-6 * diagonal, Precision::Confusion()), solids, open);
        if (left > 0) {
            std::vector<TopoDS_Shape> wider;
            std::vector<TopoDS_Shape> widerOpen;
            const std::size_t leftWider = sewFaces(faces, 1e-4 * diagonal, wider, widerOpen);
            if (leftWider < left) {
                solids = std::move(wider);
                open = std::move(widerOpen);
            }
        }
        for (TopoDS_Shape& solid : solids) {
            out.entities.push_back(
                CadEntity{.shape = SolidEntity{
                              .shape = std::make_shared<const SolidShape>(TopoDS::Solid(solid))}});
            ++out.report.sewn;
        }
        // REQ-027-07: each open shell, or free face, a surface; what is not
        // a valid one stays out.
        std::size_t failed = 0;
        for (const TopoDS_Shape& shell : open) {
            if (auto surface = detail::surfaceOf(shell)) {
                out.entities.push_back(CadEntity{.shape = *std::move(surface)});
                continue;
            }
            for (TopExp_Explorer face(shell, TopAbs_FACE); face.More(); face.Next()) {
                ++failed;
            }
        }
        if (failed > 0) {
            out.report.skip("face", CadSkip::OpenShell, failed, name);
        }
    } catch (const Standard_Failure&) {
        out.report.skip("face", CadSkip::Invalid, faces.size(), name);
    }
}

// REQ-020-12 (design §5.2 step 6): a line, a circle, an arc, an ellipse
// and a B-spline as they are (a Bezier or a conic made an exact B-spline);
// the rest approximated to 1e-6 of the diagonal of the box of the edge.
void addEdge(const TopoDS_Edge& edge, const std::string& name, LeafResult& out)
{
    try {
        if (BRep_Tool::Degenerated(edge)) {
            return;
        }
        double first = 0.0;
        double last = 0.0;
        TopLoc_Location location;
        const occ::handle<Geom_Curve> curve = BRep_Tool::Curve(edge, location, first, last);
        bool approximate = curve.IsNull();
        if (!curve.IsNull()) {
            const GeomAbs_CurveType type = GeomAdaptor_Curve(curve).GetType();
            approximate = type == GeomAbs_OffsetCurve || type == GeomAbs_OtherCurve;
        }
        std::optional<EdgeShape> shape;
        if (!approximate) {
            shape = detail::edgeShapeOf(edge);
        } else if (!curve.IsNull()) {
            const double tolerance = std::max(1e-6 * diagonalOf(edge), Precision::Confusion());
            const occ::handle<Geom_Curve> trimmed = new Geom_TrimmedCurve(curve, first, last);
            const GeomConvert_ApproxCurve approximation(trimmed, tolerance, GeomAbs_C2, 200, 8);
            if (approximation.HasResult()) {
                occ::handle<Geom_BSplineCurve> spline = approximation.Curve();
                if (!location.IsIdentity()) {
                    spline = occ::handle<Geom_BSplineCurve>::DownCast(
                        spline->Transformed(location.Transformation()));
                }
                shape = detail::edgeShapeOf(BRepBuilderAPI_MakeEdge(spline).Edge());
            }
        }
        if (!shape) {
            out.report.skip("edge", CadSkip::Invalid, 1, name);
            return;
        }
        out.report.approximated += approximate ? 1 : 0;
        out.entities.push_back(
            CadEntity{.shape = std::visit([](const auto& s) -> EntityShape { return s; }, *shape)});
    } catch (const Standard_Failure&) {
        out.report.skip("edge", CadSkip::Invalid, 1, name);
    }
}

// Design §5.2 steps 3 to 7: a leaf opened into solids, sewn faces, curves,
// and what stays out.
LeafResult readLeaf(const Leaf& leaf, const std::string& name)
{
    LeafResult out;
    TopoDS_Shape shape = leaf.shape;
    try {
        // The solids of the drawing carry no location (REQ-019b-21). A part
        // of an assembly is shared with its other places: copied, since
        // the repair changes what it works on and the leaves run in
        // parallel.
        if (!shape.Location().IsIdentity()) {
            const gp_Trsf placement = shape.Location().Transformation();
            shape =
                BRepBuilderAPI_Transform(shape.Located(TopLoc_Location()), placement, true).Shape();
        } else if (leaf.labels.size() > 1) {
            shape = BRepBuilderAPI_Copy(shape).Shape();
        }
    } catch (const Standard_Failure&) {
        out.report.skip("shape", CadSkip::Invalid, 1, name);
        return out;
    }
    const double diagonal = diagonalOf(shape);
    for (TopExp_Explorer solid(shape, TopAbs_SOLID); solid.More(); solid.Next()) {
        addSolid(solid.Current(), diagonal, name, out);
    }
    std::vector<TopoDS_Shape> faces;
    for (TopExp_Explorer face(shape, TopAbs_FACE, TopAbs_SOLID); face.More(); face.Next()) {
        faces.push_back(face.Current());
    }
    addSewn(faces, diagonal, name, out);
    for (TopExp_Explorer edge(shape, TopAbs_EDGE, TopAbs_FACE); edge.More(); edge.Next()) {
        addEdge(TopoDS::Edge(edge.Current()), name, out);
    }
    std::size_t vertices = 0;
    for (TopExp_Explorer vertex(shape, TopAbs_VERTEX, TopAbs_EDGE); vertex.More(); vertex.Next()) {
        ++vertices;
    }
    if (vertices > 0) {
        out.report.skip("vertex", CadSkip::Unsupported, vertices, name);
    }
    return out;
}

void merge(CadReport& into, const CadReport& from)
{
    into.repaired += from.repaired;
    into.sewn += from.sewn;
    into.approximated += from.approximated;
    for (const CadSkipped& skipped : from.skipped) {
        into.skip(skipped.type, skipped.reason, skipped.count);
        for (const std::string& n : skipped.names) {
            into.skip(skipped.type, skipped.reason, 0, n);
        }
    }
}

[[nodiscard]] tl::expected<CadFormat, CadReadError> formatOfFile(const std::filesystem::path& file)
{
    std::ifstream in(file, std::ios::binary);
    if (!in) {
        return tl::unexpected(
            CadReadError{.reason = CadReadReason::CannotOpen, .detail = occtFileName(file)});
    }
    std::string head(4096, '\0');
    in.read(head.data(), static_cast<std::streamsize>(head.size()));
    head.resize(static_cast<std::size_t>(in.gcount()));
    return cadFormatOf(head);
}

[[nodiscard]] Quantity_Color occtColorOf(const Color& color)
{
    return {color.r / 255.0, color.g / 255.0, color.b / 255.0, Quantity_TOC_sRGB};
}

// A polyline as a wire of its pieces; a compound of them when they make no
// wire.
[[nodiscard]] TopoDS_Shape polylineShape(const PolylineEntity& polyline)
{
    BRepBuilderAPI_MakeWire wire;
    std::vector<TopoDS_Edge> edges;
    for (const EntityShape& piece : exploded(polyline)) {
        if (const auto edge = asEdgeShape(piece)) {
            edges.push_back(detail::occtEdgeOf(*edge));
            wire.Add(edges.back());
        }
    }
    if (wire.IsDone()) {
        return wire.Wire();
    }
    const BRep_Builder builder;
    TopoDS_Compound compound;
    builder.MakeCompound(compound);
    for (const TopoDS_Edge& edge : edges) {
        builder.Add(compound, edge);
    }
    return compound;
}

// Design §5.3: the shape of an entity in the STEP; none for a dimension or
// what OpenCASCADE refuses.
[[nodiscard]] std::optional<TopoDS_Shape> exportShape(const Entity& entity)
{
    return std::visit(
        [](const auto& s) -> std::optional<TopoDS_Shape> {
            using S = std::decay_t<decltype(s)>;
            if constexpr (std::is_same_v<S, SolidEntity>) {
                if (!s.shape) {
                    return std::nullopt;
                }
                return TopoDS_Shape(s.shape->solid());
            } else if constexpr (std::is_same_v<S, SurfaceEntity>) {
                // REQ-027-07: the open shell as it is.
                if (!s.shape) {
                    return std::nullopt;
                }
                return s.shape->root();
            } else if constexpr (std::is_same_v<S, RegionEntity>) {
                const auto face = detail::regionFace(s);
                if (!face) {
                    return std::nullopt;
                }
                // In a shell, as the surfaces: a lone face loses its layer
                // on the way back (REQ-027-07 reads it as a surface).
                TopoDS_Shell shell;
                const BRep_Builder builder;
                builder.MakeShell(shell);
                builder.Add(shell, *face);
                return TopoDS_Shape(shell);
            } else if constexpr (std::is_same_v<S, PointEntity>) {
                return TopoDS_Shape(BRepBuilderAPI_MakeVertex(
                                        gp_Pnt(s.position.x(), s.position.y(), s.position.z()))
                                        .Vertex());
            } else if constexpr (std::is_same_v<S, PolylineEntity>) {
                return polylineShape(s);
            } else if constexpr (std::is_same_v<S, DimensionEntity>) {
                return std::nullopt;
            } else {
                const auto edge = asEdgeShape(EntityShape(s));
                return edge ? std::optional<TopoDS_Shape>(detail::occtEdgeOf(*edge)) : std::nullopt;
            }
        },
        entity.shape);
}

[[nodiscard]] std::string_view kindName(const EntityShape& shape)
{
    static constexpr std::array<std::string_view, kEntityKinds> kNames{
        "point",  "line",      "polyline", "circle", "arc",    "ellipse",
        "spline", "dimension", "region",   "solid",  "surface"};
    return kNames[shape.index()];
}

} // namespace

tl::expected<CadImport, CadReadError> readStepIges(const std::filesystem::path& file, double unit,
                                                   const CadProgress& progress)
{
    const auto format = formatOfFile(file);
    if (!format) {
        return tl::unexpected(format.error());
    }
    if (*format == CadFormat::Dxf) {
        return tl::unexpected(CadReadError{.reason = CadReadReason::WrongFormat, .detail = "DXF"});
    }
    constexpr double kReadShare = 0.6;
    auto document = detail::readDocument(file, *format, unit, progress, 0.0, kReadShare);
    if (!document) {
        return tl::unexpected(document.error());
    }
    try {
        const TDF_Label main = document->document->Main();
        const occ::handle<XCAFDoc_ShapeTool> shapes = XCAFDoc_DocumentTool::ShapeTool(main);
        const occ::handle<XCAFDoc_ColorTool> colors = XCAFDoc_DocumentTool::ColorTool(main);
        const occ::handle<XCAFDoc_LayerTool> layers = XCAFDoc_DocumentTool::LayerTool(main);
        NCollection_Sequence<TDF_Label> free;
        shapes->GetFreeShapes(free);
        std::vector<Leaf> leaves;
        for (const TDF_Label& label : free) {
            collectLeaves(shapes, label, TopLoc_Location(), {}, leaves);
        }

        // What XCAF knows of each leaf, read here: the document is not
        // for many threads.
        struct Style
        {
            std::string name;
            std::optional<std::string> layer;
            std::optional<Color> solidColor;
            std::optional<Color> curveColor;
        };
        std::vector<Style> styles;
        styles.reserve(leaves.size());
        for (const Leaf& leaf : leaves) {
            styles.push_back(Style{.name = nameOf(leaf.labels),
                                   .layer = layerOf(layers, leaf.labels),
                                   .solidColor = colorOf(colors, leaf.labels, false),
                                   .curveColor = colorOf(colors, leaf.labels, true)});
        }

        // Design §5.2 step 8: the leaves in parallel, each on its own shapes.
        std::vector<LeafResult> results(leaves.size());
        std::mutex reporting;
        std::size_t done = 0;
        tbb::parallel_for(tbb::blocked_range<std::size_t>(0, leaves.size(), 1),
                          [&](const tbb::blocked_range<std::size_t>& range) {
                              for (std::size_t i = range.begin(); i != range.end(); ++i) {
                                  if (progress.stopped()) {
                                      return;
                                  }
                                  results[i] = readLeaf(leaves[i], styles[i].name);
                                  const std::scoped_lock lock(reporting);
                                  ++done;
                                  progress(kReadShare +
                                           ((1.0 - kReadShare) * static_cast<double>(done) /
                                            static_cast<double>(leaves.size())));
                              }
                          });
        if (progress.stopped()) {
            return tl::unexpected(CadReadError{.reason = CadReadReason::Cancelled});
        }

        CadImport imported;
        imported.report.fileUnit = document->fileUnit;
        for (std::size_t i = 0; i < leaves.size(); ++i) {
            const Style& style = styles[i];
            std::optional<std::size_t> layer;
            if (style.layer) {
                const auto found =
                    std::ranges::find(imported.layers, *style.layer, &CadLayer::name);
                layer = static_cast<std::size_t>(found - imported.layers.begin());
                if (found == imported.layers.end()) {
                    imported.layers.push_back(CadLayer{.name = *style.layer});
                }
            }
            for (CadEntity& entity : results[i].entities) {
                entity.layer = layer;
                entity.color =
                    bodyOf(entity.shape) != nullptr ? style.solidColor : style.curveColor;
                ++imported.report.entities[entity.shape.index()];
                imported.entities.push_back(std::move(entity));
            }
            merge(imported.report, results[i].report);
        }
        return imported;
    } catch (const Standard_Failure& failure) {
        return tl::unexpected(
            CadReadError{.reason = CadReadReason::Corrupt, .detail = detail::failureText(failure)});
    }
}

} // namespace fem::geom

namespace fem::geom {

tl::expected<CadReport, CadWriteError> writeStep(const Drawing& drawing,
                                                 std::span<const Entity* const> entities,
                                                 const std::filesystem::path& file, double unit,
                                                 const CadProgress& progress)
{
    if (entities.empty()) {
        return tl::unexpected(CadWriteError{.reason = CadWriteReason::Nothing});
    }
    constexpr double kBuildShare = 0.3;
    CadReport report;
    occ::handle<TDocStd_Document> document;
    try {
        document = detail::newDocument(unit);
        const TDF_Label main = document->Main();
        const occ::handle<XCAFDoc_ShapeTool> shapes = XCAFDoc_DocumentTool::ShapeTool(main);
        const occ::handle<XCAFDoc_ColorTool> colors = XCAFDoc_DocumentTool::ColorTool(main);
        const occ::handle<XCAFDoc_LayerTool> layers = XCAFDoc_DocumentTool::LayerTool(main);
        for (std::size_t i = 0; i < entities.size(); ++i) {
            if (progress.stopped()) {
                return tl::unexpected(CadWriteError{.reason = CadWriteReason::Cancelled});
            }
            const Entity& entity = *entities[i];
            const auto shape = exportShape(entity);
            if (!shape) {
                report.skip(kindName(entity.shape),
                            isDimension(entity) ? CadSkip::Unsupported : CadSkip::Invalid);
                continue;
            }
            const TDF_Label label = shapes->AddShape(*shape, false);
            const bool surface = isSolid(entity) || isSurface(entity) || isRegion(entity);
            colors->SetColor(label, occtColorOf(drawing.colorOf(entity)),
                             surface ? XCAFDoc_ColorSurf : XCAFDoc_ColorCurv);
            if (const Layer* layer = drawing.findLayer(entity.layer)) {
                layers->SetLayer(label, TCollection_ExtendedString(layer->name.c_str(), true));
            }
            ++report.entities[entity.shape.index()];
            progress(kBuildShare * static_cast<double>(i + 1) /
                     static_cast<double>(entities.size()));
        }
    } catch (const Standard_Failure& failure) {
        return tl::unexpected(CadWriteError{.reason = CadWriteReason::Failed,
                                            .detail = detail::failureText(failure)});
    }
    if (std::ranges::all_of(report.entities, [](std::size_t n) { return n == 0; })) {
        return tl::unexpected(CadWriteError{.reason = CadWriteReason::Nothing});
    }

    std::filesystem::path temporary = file;
    temporary += ".tmp";
    const auto removeTemporary = [&temporary] {
        std::error_code ignored;
        std::filesystem::remove(temporary, ignored);
    };
    const auto written = detail::writeStepDocument(document, temporary, progress, kBuildShare, 1.0);
    if (!written) {
        removeTemporary();
        return tl::unexpected(written.error());
    }
    std::error_code error;
    std::filesystem::rename(temporary, file, error);
    if (error) {
        removeTemporary();
        return tl::unexpected(
            CadWriteError{.reason = CadWriteReason::CannotWrite,
                          .detail = "cannot replace the file: " + error.message()});
    }
    return report;
}

} // namespace fem::geom
