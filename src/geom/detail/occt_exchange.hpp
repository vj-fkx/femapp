#pragma once

// Feature 020 (design §5.2, §5.3, §10; ADR 0019): the XCAF documents of the
// STEP and IGES exchange. Only the .cpp files of geom and its unit tests
// include it.

#include <fem/geom/cad_exchange.hpp>

#include <TDocStd_Document.hxx>
#include <UnitsMethods_LengthUnit.hxx>
#include <tl/expected.hpp>

#include <filesystem>
#include <mutex>
#include <optional>
#include <string>
#include <string_view>

namespace fem::geom::detail {

// Design §10: the reader of IGES still takes its settings from the global
// Interface_Static, so every read and write of STEP and IGES holds this.
[[nodiscard]] std::mutex& exchangeMutex();

// The length unit of OpenCASCADE nearest to `unit` (a drawing unit in
// metres): m, cm, mm, in, ft, km, mil, micron, microinch.
[[nodiscard]] UnitsMethods_LengthUnit lengthUnitOf(double unit);

// A new XCAF document whose lengths are in `unit` (metres). Each read and
// write has its own: nothing is shared between jobs.
[[nodiscard]] occ::handle<TDocStd_Document> newDocument(double unit);

// A file read: the document, and the length unit the file declares
// (metres), when it can be told.
struct ReadDocument
{
    occ::handle<TDocStd_Document> document;
    std::optional<double> fileUnit;
};

// Design §5.2 step 1: `file` read into a new document in `unit`, with the
// colors, the layers and the names; the progress goes from `from` to `to`.
// Holds exchangeMutex(). CannotOpen when the file is not there, Corrupt
// (with the message of OpenCASCADE) when the reader refuses it,
// Cancelled when stopped.
[[nodiscard]] tl::expected<ReadDocument, CadReadError>
readDocument(const std::filesystem::path& file, CadFormat format, double unit,
             const CadProgress& progress, double from = 0.0, double to = 1.0);

// Design §5.3: `document` written to `file` as STEP AP214 in the unit of
// the document. Holds exchangeMutex(). The caller renames the file.
[[nodiscard]] tl::expected<void, CadWriteError>
writeStepDocument(const occ::handle<TDocStd_Document>& document, const std::filesystem::path& file,
                  const CadProgress& progress, double from = 0.0, double to = 1.0);

// The length in metres of a unit of STEP by its name ("millimetre",
// "inch"...); std::nullopt for a name not known.
[[nodiscard]] std::optional<double> stepUnitInMetres(std::string_view name);

// The file name as OpenCASCADE takes it (UTF-8).
[[nodiscard]] std::string occtFileName(const std::filesystem::path& file);

} // namespace fem::geom::detail
