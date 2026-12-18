#pragma once

// Feature 020 (design §4, §7; REQ-020-04, 05, 27): the words of the CAD
// import and export, apart from the widgets so that they can be tested.

#include <fem/geom/cad_exchange.hpp>

#include <QString>
#include <QStringList>

#include <cstddef>
#include <string_view>

namespace fem::app {

// The kind of an entity of the drawing (by its EntityShape index), with
// its count: "3 solids", "1 line".
[[nodiscard]] QString cadKindText(std::size_t index, std::size_t count);
// A type left out, as the file names it, or ours ("face", "vertex"...).
[[nodiscard]] QString cadTypeText(std::string_view type);
[[nodiscard]] QString cadSkipText(geom::CadSkip reason);
// REQ-020-05: why a file could not be read, with the line of a DXF.
[[nodiscard]] QString cadReadErrorText(const geom::CadReadError& error);
[[nodiscard]] QString cadWriteErrorText(const geom::CadWriteError& error);
// REQ-020-04: the report, a line each: what came in or went out, what was
// changed on the way, what stayed out, the unit.
[[nodiscard]] QStringList cadReportLines(const geom::CadReport& report, bool imported);
// "The file has nothing that the drawing can take."
[[nodiscard]] QString cadNothingImported();
[[nodiscard]] QString cadAlreadyRunning();

// The filters of the file dialogs.
[[nodiscard]] QString cadImportFilter();
[[nodiscard]] QString cadExportFilter();
[[nodiscard]] QString cadStepFilter();
[[nodiscard]] QString cadDxfFilter();

// IMPORT and EXPORT of the command line (REQ-020-01, 21).
[[nodiscard]] bool isCadImportCommand(const QString& text);
[[nodiscard]] bool isCadExportCommand(const QString& text);

} // namespace fem::app
