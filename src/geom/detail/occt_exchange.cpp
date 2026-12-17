#include "detail/occt_exchange.hpp"

#include "detail/occt_progress.hpp"

#include <DESTEP_Parameters.hxx>
#include <IFSelect_ReturnStatus.hxx>
#include <IGESCAFControl_Reader.hxx>
#include <IGESControl_Controller.hxx>
#include <Message_ProgressRange.hxx>
#include <STEPCAFControl_Controller.hxx>
#include <STEPCAFControl_Reader.hxx>
#include <STEPCAFControl_Writer.hxx>
#include <Standard_Failure.hxx>
#include <XCAFDoc_DocumentTool.hxx>

#include <array>
#include <cmath>
#include <filesystem>
#include <mutex>
#include <string>
#include <system_error>
#include <utility>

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

tl::expected<occ::handle<TDocStd_Document>, CadReadError>
readDocument(const std::filesystem::path& file, CadFormat format, double unit,
             const CadProgress& progress, double from, double to)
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
        occ::handle<TDocStd_Document> document = newDocument(unit);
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
            transferred = reader.Transfer(document, indicator->Start());
        }
        if (progress.stopped()) {
            return readError(CadReadReason::Cancelled);
        }
        if (!transferred) {
            return readError(CadReadReason::Corrupt, "the file could not be transferred");
        }
        return document;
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
        return tl::unexpected(
            CadWriteError{.reason = CadWriteReason::Failed, .detail = failureText(failure)});
    }
}

} // namespace fem::geom::detail
