#include <fem/geom/cad_exchange.hpp>

#include <catch2/catch_test_macros.hpp>

#include <string>
#include <string_view>

// Feature 020, T01 (design §4, §5.1; REQ-020-01, 05): the format of a CAD
// file from its first bytes, and the report of what stayed out.

namespace {

using fem::geom::CadFormat;
using fem::geom::cadFormatOf;
using fem::geom::CadReadReason;
using fem::geom::CadReport;
using fem::geom::CadSkip;

// An IGES start line: 72 columns of text, "S", the sequence number.
std::string igesLine(char section, std::string_view eol)
{
    std::string line(72, ' ');
    line.replace(0, 14, "femapp fixture");
    line += section;
    line += "      1";
    line += eol;
    return line;
}

} // namespace

TEST_CASE("a STEP file is told by its first line", "[cad][format]")
{
    CHECK(cadFormatOf("ISO-10303-21;\nHEADER;\n") == CadFormat::Step);
    CHECK(cadFormatOf("ISO-10303-21;\r\nHEADER;\r\n") == CadFormat::Step);
    CHECK(cadFormatOf("\xEF\xBB\xBF  \r\n\tISO-10303-21;\n") == CadFormat::Step);
    CHECK(cadFormatOf("ISO-10303-21;") == CadFormat::Step);
}

TEST_CASE("an IGES file is told by the column 73 of its first line", "[cad][format]")
{
    CHECK(cadFormatOf(igesLine('S', "\n") + igesLine('G', "\n")) == CadFormat::Iges);
    CHECK(cadFormatOf(igesLine('S', "\r\n") + igesLine('G', "\r\n")) == CadFormat::Iges);
    CHECK(cadFormatOf("\n   \n" + igesLine('S', "\n")) == CadFormat::Iges);
    CHECK(cadFormatOf("\xEF\xBB\xBF" + igesLine('S', "\n")) == CadFormat::Iges);

    // A compressed IGES ("C"), a line too long or too short: not IGES.
    CHECK(cadFormatOf(igesLine('C', "\n")).error().reason == CadReadReason::WrongFormat);
    CHECK(cadFormatOf(std::string(72, ' ') + "S       1   extra\n").error().reason ==
          CadReadReason::WrongFormat);
    CHECK(cadFormatOf(std::string(40, ' ') + "S\n").error().reason == CadReadReason::WrongFormat);
}

TEST_CASE("a DXF file is told by its first section", "[cad][format]")
{
    CHECK(cadFormatOf("0\nSECTION\n2\nHEADER\n") == CadFormat::Dxf);
    CHECK(cadFormatOf("  0\r\nSECTION\r\n  2\r\nENTITIES\r\n") == CadFormat::Dxf);
    CHECK(cadFormatOf("\xEF\xBB\xBF\n\n  0\nSECTION  \n") == CadFormat::Dxf);
    CHECK(cadFormatOf("999\nmade by hand\n999\nsecond comment\n0\nSECTION\n") == CadFormat::Dxf);

    CHECK(cadFormatOf("0\nEOF\n").error().reason == CadReadReason::WrongFormat);
    CHECK(cadFormatOf("0\n").error().reason == CadReadReason::WrongFormat);
    CHECK(cadFormatOf("999\nonly a comment\n").error().reason == CadReadReason::WrongFormat);
}

TEST_CASE("a DWG and a binary DXF are named in the refusal", "[cad][format]")
{
    const auto dwg = cadFormatOf(std::string_view("AC1032\0\0\0\0\0\x0f", 12));
    REQUIRE_FALSE(dwg.has_value());
    CHECK(dwg.error().reason == CadReadReason::UnsupportedVersion);
    CHECK(dwg.error().detail == fem::geom::kDwgFormat);

    const auto binary = cadFormatOf(std::string_view("AutoCAD Binary DXF\r\n\x1a\0", 22));
    REQUIRE_FALSE(binary.has_value());
    CHECK(binary.error().reason == CadReadReason::UnsupportedVersion);
    CHECK(binary.error().detail == fem::geom::kBinaryDxfFormat);

    // "AC10" without two digits is not a DWG.
    CHECK(cadFormatOf("AC10xx").error().reason == CadReadReason::WrongFormat);
}

TEST_CASE("empty and unknown contents are the wrong format", "[cad][format]")
{
    CHECK(cadFormatOf("").error().reason == CadReadReason::WrongFormat);
    CHECK(cadFormatOf("   \n\r\n").error().reason == CadReadReason::WrongFormat);
    CHECK(cadFormatOf("\xEF\xBB\xBF").error().reason == CadReadReason::WrongFormat);
    CHECK(cadFormatOf("solid cube\n  facet normal 0 0 1\n").error().reason ==
          CadReadReason::WrongFormat);
    CHECK(cadFormatOf(std::string_view("\x89PNG\r\n\x1a\n", 8)).error().reason ==
          CadReadReason::WrongFormat);
    CHECK(cadFormatOf("ISO-10303-2").error().reason == CadReadReason::WrongFormat);
}

TEST_CASE("the report gathers what stayed out by type and reason", "[cad][report]")
{
    CadReport report;
    report.skip("MTEXT", CadSkip::Unsupported, 3);
    report.skip("MTEXT", CadSkip::Unsupported);
    report.skip("MTEXT", CadSkip::PaperSpace);
    report.skip("solid", CadSkip::Invalid, 1, "bracket");
    report.skip("solid", CadSkip::Invalid, 1);

    REQUIRE(report.skipped.size() == 3);
    CHECK(report.skipped[0].type == "MTEXT");
    CHECK(report.skipped[0].reason == CadSkip::Unsupported);
    CHECK(report.skipped[0].count == 4);
    CHECK(report.skipped[1].reason == CadSkip::PaperSpace);
    CHECK(report.skipped[1].count == 1);
    CHECK(report.skipped[2].count == 2);
    CHECK(report.skipped[2].names == std::vector<std::string>{"bracket"});

    // Only the first 20 names are kept.
    for (int i = 0; i < 30; ++i) {
        report.skip("face", CadSkip::OpenShell, 1, "part " + std::to_string(i));
    }
    CHECK(report.skipped[3].count == 30);
    CHECK(report.skipped[3].names.size() == 20);
    CHECK(report.skipped[3].names.back() == "part 19");
}
