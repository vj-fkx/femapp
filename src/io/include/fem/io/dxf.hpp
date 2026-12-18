#pragma once

// Feature 020 (design §4, §5.4 to 5.6): DXF in and out.

#include <fem/geom/cad_exchange.hpp>
#include <fem/geom/drawing.hpp>

#include <tl/expected.hpp>

#include <filesystem>
#include <span>
#include <string>
#include <string_view>

namespace fem::io {

// REQ-020-15 to 20 (design §5.5): an ASCII DXF, R12 to 2018, in drawing
// units of `unit` metres: the model space, the blocks exploded, the
// dimensions as dimensions; the rest counted in the report.
[[nodiscard]] tl::expected<geom::CadImport, geom::CadReadError>
readDxf(const std::filesystem::path& file, double unit, const geom::CadProgress& progress);
// The same, from the text in memory: the tests and the fuzzer.
[[nodiscard]] tl::expected<geom::CadImport, geom::CadReadError>
parseDxf(std::string_view text, double unit, const geom::CadProgress& progress = {});

// REQ-020-23, 24 (design §5.6): the DXF 2013 of `entities`, with the tables
// of `drawing` they use, in its unit (`unit` metres). The regions and the
// solids go as their edges, counted in `report.asEdges`.
[[nodiscard]] std::string dxfText(const geom::Drawing& drawing,
                                  std::span<const geom::Entity* const> entities, double unit,
                                  geom::CadReport& report);
// REQ-020-21, 25: through `file`.tmp renamed at the end; Nothing when there
// is nothing to write.
[[nodiscard]] tl::expected<geom::CadReport, geom::CadWriteError>
writeDxf(const geom::Drawing& drawing, std::span<const geom::Entity* const> entities,
         const std::filesystem::path& file, double unit, const geom::CadProgress& progress);

} // namespace fem::io
