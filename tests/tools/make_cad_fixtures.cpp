// Feature 020, T04 (design §8, §10): writes the STEP and IGES files the tests
// of the CAD import read, with OpenCASCADE directly (not through the writer
// of geom), so that the reading is not tested against itself.
//
//   make_cad_fixtures <folder>
//
// The files, all with lengths in millimetres unless the name says "in":
// - part_mm.step, part_in.step, part_mm.igs, part_in.igs: a bushing (a
//   cylinder of radius 10 and height 20 with a hole of radius 4), named
//   "bushing", red, on the layer "Parts";
// - assembly.step: the bushing at (0, 0, 0), (50, 0, 0) and (0, 50, 0),
//   under the assembly "frame";
// - styled.step, styled.igs: a box 10 x 20 x 30 ("wall", red, layer
//   "Walls") and a cylinder of radius 5 and height 10 at (100, 0, 0)
//   ("column", blue, layer "Columns");
// - loose_faces.step: the six faces of the box, each on its own edges;
// - open_surface.step: five faces of the box (no top), as a shell;
// - wires.step, wires.igs: loose edges (a line, a circle, an arc of an
//   ellipse, a B-spline, a Bezier curve, an offset of it), a wire of three
//   lines, and a loose vertex;
// - vertex.step: only a loose vertex, nothing that the drawing takes;
// - truncated.step: the first half of part_mm.step.

#include <Quantity_Color.hxx>

#include <BRepAlgoAPI_Cut.hxx>
#include <BRepBuilderAPI_Copy.hxx>
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakePolygon.hxx>
#include <BRepBuilderAPI_MakeVertex.hxx>
#include <BRepBuilderAPI_Sewing.hxx>
#include <BRepBuilderAPI_Transform.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <BRep_Builder.hxx>
#include <DESTEP_Parameters.hxx>
#include <Geom_BSplineCurve.hxx>
#include <Geom_BezierCurve.hxx>
#include <Geom_OffsetCurve.hxx>
#include <IGESCAFControl_Writer.hxx>
#include <IGESControl_Controller.hxx>
#include <NCollection_Array1.hxx>
#include <STEPCAFControl_Controller.hxx>
#include <STEPCAFControl_Writer.hxx>
#include <TCollection_ExtendedString.hxx>
#include <TDataStd_Name.hxx>
#include <TDocStd_Document.hxx>
#include <TopExp_Explorer.hxx>
#include <TopLoc_Location.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Compound.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Shell.hxx>
#include <XCAFDoc_ColorTool.hxx>
#include <XCAFDoc_DocumentTool.hxx>
#include <XCAFDoc_LayerTool.hxx>
#include <XCAFDoc_ShapeTool.hxx>
#include <XSControl_WorkSession.hxx>
#include <gp_Ax2.hxx>
#include <gp_Circ.hxx>
#include <gp_Elips.hxx>
#include <gp_Pnt.hxx>
#include <gp_Trsf.hxx>

#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <numbers>
#include <stdexcept>
#include <string>

namespace {

namespace fs = std::filesystem;

constexpr double kMillimetre = 1e-3;

occ::handle<TDocStd_Document> newDocument(double unit = kMillimetre)
{
    occ::handle<TDocStd_Document> document = new TDocStd_Document("BinXCAF");
    XCAFDoc_DocumentTool::Set(document->Main());
    XCAFDoc_DocumentTool::SetLengthUnit(document, unit);
    return document;
}

occ::handle<XCAFDoc_ShapeTool> shapes(const occ::handle<TDocStd_Document>& document)
{
    return XCAFDoc_DocumentTool::ShapeTool(document->Main());
}

// A free shape (or a part of an assembly) with its name, color and layer.
TDF_Label addPart(const occ::handle<TDocStd_Document>& document, const TopoDS_Shape& shape,
                  const char* name, const Quantity_Color& color, const char* layer)
{
    const TDF_Label label = shapes(document)->AddShape(shape, false);
    TDataStd_Name::Set(label, TCollection_ExtendedString(name));
    XCAFDoc_DocumentTool::ColorTool(document->Main())->SetColor(label, color, XCAFDoc_ColorGen);
    XCAFDoc_DocumentTool::LayerTool(document->Main())
        ->SetLayer(label, TCollection_ExtendedString(layer));
    return label;
}

TopoDS_Shape bushing()
{
    const TopoDS_Shape outer = BRepPrimAPI_MakeCylinder(10.0, 20.0).Shape();
    const TopoDS_Shape hole = BRepPrimAPI_MakeCylinder(4.0, 20.0).Shape();
    return BRepAlgoAPI_Cut(outer, hole).Shape();
}

TopoDS_Shape box()
{
    return BRepPrimAPI_MakeBox(10.0, 20.0, 30.0).Shape();
}

void writeStep(const occ::handle<TDocStd_Document>& document, const fs::path& file,
               UnitsMethods_LengthUnit unit)
{
    DESTEP_Parameters parameters;
    parameters.WriteSchema = DESTEP_Parameters::WriteMode_StepSchema_AP214IS;
    parameters.WriteUnit = unit;
    STEPCAFControl_Writer writer;
    if (!writer.Perform(document, file.string().c_str(), parameters)) {
        throw std::runtime_error("cannot write " + file.string());
    }
}

// `unit`: "MM" or "IN", the unit the file is written in.
void writeIges(const occ::handle<TDocStd_Document>& document, const fs::path& file,
               const char* unit = "MM")
{
    const occ::handle<XSControl_WorkSession> session = new XSControl_WorkSession;
    session->SelectNorm("IGES");
    IGESCAFControl_Writer writer(session, unit);
    if (!writer.Transfer(document) || !writer.Write(file.string().c_str())) {
        throw std::runtime_error("cannot write " + file.string());
    }
}

// The bushing in a document of `unit` (metres), the same size in it.
occ::handle<TDocStd_Document> partDocument(double unit = kMillimetre)
{
    occ::handle<TDocStd_Document> document = newDocument(unit);
    gp_Trsf scale;
    scale.SetScale(gp::Origin(), kMillimetre / unit);
    addPart(document, BRepBuilderAPI_Transform(bushing(), scale, true).Shape(), "bushing",
            Quantity_Color(1.0, 0.0, 0.0, Quantity_TOC_RGB), "Parts");
    return document;
}

occ::handle<TDocStd_Document> assemblyDocument()
{
    occ::handle<TDocStd_Document> document = newDocument();
    const occ::handle<XCAFDoc_ShapeTool> tool = shapes(document);
    const TDF_Label part = addPart(document, bushing(), "bushing",
                                   Quantity_Color(1.0, 0.0, 0.0, Quantity_TOC_RGB), "Parts");
    const TDF_Label assembly = tool->NewShape();
    TDataStd_Name::Set(assembly, TCollection_ExtendedString("frame"));
    for (const gp_Vec& at : {gp_Vec(0, 0, 0), gp_Vec(50, 0, 0), gp_Vec(0, 50, 0)}) {
        gp_Trsf move;
        move.SetTranslation(at);
        tool->AddComponent(assembly, part, TopLoc_Location(move));
    }
    tool->UpdateAssemblies();
    return document;
}

occ::handle<TDocStd_Document> styledDocument()
{
    occ::handle<TDocStd_Document> document = newDocument();
    addPart(document, box(), "wall", Quantity_Color(1.0, 0.0, 0.0, Quantity_TOC_RGB), "Walls");
    const TopoDS_Shape column =
        BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(100, 0, 0), gp::DZ()), 5.0, 10.0).Shape();
    addPart(document, column, "column", Quantity_Color(0.0, 0.0, 1.0, Quantity_TOC_RGB), "Columns");
    return document;
}

// The faces of the box, each copied on its own edges (nothing shared).
occ::handle<TDocStd_Document> looseFacesDocument()
{
    const BRep_Builder builder;
    TopoDS_Compound faces;
    builder.MakeCompound(faces);
    for (TopExp_Explorer face(box(), TopAbs_FACE); face.More(); face.Next()) {
        builder.Add(faces, BRepBuilderAPI_Copy(face.Current()).Shape());
    }
    occ::handle<TDocStd_Document> document = newDocument();
    shapes(document)->AddShape(faces, false);
    return document;
}

// Five faces of the box sewn into an open shell (the top left out).
occ::handle<TDocStd_Document> openSurfaceDocument()
{
    BRepBuilderAPI_Sewing sewing;
    int index = 0;
    for (TopExp_Explorer face(box(), TopAbs_FACE); face.More(); face.Next(), ++index) {
        if (index != 5) {
            sewing.Add(face.Current());
        }
    }
    sewing.Perform();
    occ::handle<TDocStd_Document> document = newDocument();
    shapes(document)->AddShape(sewing.SewedShape(), false);
    return document;
}

occ::handle<TDocStd_Document> wiresDocument()
{
    const BRep_Builder builder;
    TopoDS_Compound loose;
    builder.MakeCompound(loose);
    builder.Add(loose, BRepBuilderAPI_MakeEdge(gp_Pnt(0, 0, 0), gp_Pnt(10, 0, 0)).Edge());
    builder.Add(loose,
                BRepBuilderAPI_MakeEdge(gp_Circ(gp_Ax2(gp_Pnt(20, 0, 0), gp::DZ()), 5.0)).Edge());
    builder.Add(loose,
                BRepBuilderAPI_MakeEdge(gp_Elips(gp_Ax2(gp_Pnt(40, 0, 0), gp::DZ()), 6.0, 3.0), 0.0,
                                        std::numbers::pi / 2.0)
                    .Edge());

    NCollection_Array1<gp_Pnt> poles(1, 4);
    poles(1) = gp_Pnt(0, 20, 0);
    poles(2) = gp_Pnt(5, 30, 0);
    poles(3) = gp_Pnt(10, 10, 0);
    poles(4) = gp_Pnt(15, 20, 0);
    NCollection_Array1<double> knots(1, 2);
    knots(1) = 0.0;
    knots(2) = 1.0;
    NCollection_Array1<int> multiplicities(1, 2);
    multiplicities(1) = 4;
    multiplicities(2) = 4;
    const occ::handle<Geom_BSplineCurve> spline =
        new Geom_BSplineCurve(poles, knots, multiplicities, 3);
    builder.Add(loose, BRepBuilderAPI_MakeEdge(spline).Edge());

    NCollection_Array1<gp_Pnt> bezierPoles(1, 3);
    bezierPoles(1) = gp_Pnt(20, 20, 0);
    bezierPoles(2) = gp_Pnt(25, 30, 0);
    bezierPoles(3) = gp_Pnt(30, 20, 0);
    const occ::handle<Geom_BezierCurve> bezier = new Geom_BezierCurve(bezierPoles);
    builder.Add(loose, BRepBuilderAPI_MakeEdge(bezier).Edge());
    const occ::handle<Geom_OffsetCurve> offset = new Geom_OffsetCurve(bezier, 1.0, gp::DZ());
    builder.Add(loose, BRepBuilderAPI_MakeEdge(offset).Edge());

    BRepBuilderAPI_MakePolygon polygon;
    polygon.Add(gp_Pnt(0, 40, 0));
    polygon.Add(gp_Pnt(10, 40, 0));
    polygon.Add(gp_Pnt(10, 50, 0));
    polygon.Add(gp_Pnt(0, 50, 5));
    builder.Add(loose, polygon.Wire());
    builder.Add(loose, BRepBuilderAPI_MakeVertex(gp_Pnt(50, 50, 0)).Vertex());

    occ::handle<TDocStd_Document> document = newDocument();
    shapes(document)->AddShape(loose, false);
    return document;
}

occ::handle<TDocStd_Document> vertexDocument()
{
    occ::handle<TDocStd_Document> document = newDocument();
    shapes(document)->AddShape(BRepBuilderAPI_MakeVertex(gp_Pnt(1, 2, 3)).Vertex(), false);
    return document;
}

void writeHalf(const fs::path& from, const fs::path& to)
{
    std::ifstream in(from, std::ios::binary);
    const std::string text{std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>()};
    std::ofstream(to, std::ios::binary) << text.substr(0, text.size() / 2);
}

} // namespace

int main(int argc, char** argv)
{
    if (argc != 2) {
        std::fputs("usage: make_cad_fixtures <folder>\n", stderr);
        return 2;
    }
    try {
        const fs::path folder = argv[1];
        fs::create_directories(folder);
        STEPCAFControl_Controller::Init();
        IGESControl_Controller::Init();

        writeStep(partDocument(), folder / "part_mm.step", UnitsMethods_LengthUnit_Millimeter);
        writeStep(partDocument(), folder / "part_in.step", UnitsMethods_LengthUnit_Inch);
        writeIges(partDocument(), folder / "part_mm.igs");
        writeIges(partDocument(), folder / "part_in.igs", "IN");
        writeStep(assemblyDocument(), folder / "assembly.step", UnitsMethods_LengthUnit_Millimeter);
        writeStep(styledDocument(), folder / "styled.step", UnitsMethods_LengthUnit_Millimeter);
        writeIges(styledDocument(), folder / "styled.igs");
        writeStep(looseFacesDocument(), folder / "loose_faces.step",
                  UnitsMethods_LengthUnit_Millimeter);
        writeStep(openSurfaceDocument(), folder / "open_surface.step",
                  UnitsMethods_LengthUnit_Millimeter);
        writeStep(wiresDocument(), folder / "wires.step", UnitsMethods_LengthUnit_Millimeter);
        writeIges(wiresDocument(), folder / "wires.igs");
        writeStep(vertexDocument(), folder / "vertex.step", UnitsMethods_LengthUnit_Millimeter);
        writeHalf(folder / "part_mm.step", folder / "truncated.step");
    } catch (const std::exception& error) { // Standard_Failure too
        std::fprintf(stderr, "make_cad_fixtures: %s\n", error.what());
        return 1;
    }
    return 0;
}
