#include "view_state.hpp"

#include <fem/render/viewport.hpp>

#include <Eigen/Core>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <utility>

namespace fem::app {

namespace {

using Json = nlohmann::json;
using core::ResultQuantity;

template <typename E>
using Names = std::span<const std::pair<E, std::string_view>>;

constexpr std::array<std::pair<render::Projection, std::string_view>, 2> kProjections{{
    {render::Projection::Perspective, "Perspective"},
    {render::Projection::Orthographic, "Orthographic"},
}};
constexpr std::array<std::pair<render::DisplayMode, std::string_view>, 3> kDisplayModes{{
    {render::DisplayMode::ShadedWithEdges, "ShadedWithEdges"},
    {render::DisplayMode::Shaded, "Shaded"},
    {render::DisplayMode::Wireframe, "Wireframe"},
}};
constexpr std::array<std::pair<render::ColorMode, std::string_view>, 3> kColorModes{{
    {render::ColorMode::ByDimension, "ByDimension"},
    {render::ColorMode::ByGroup, "ByGroup"},
    {render::ColorMode::ByQuality, "ByQuality"},
}};
constexpr std::array<std::pair<ScaleMode, std::string_view>, 3> kScaleModes{{
    {ScaleMode::Automatic, "Automatic"},
    {ScaleMode::User, "User"},
    {ScaleMode::Real, "Real"},
}};
// REQ-024-18.
constexpr std::array<std::pair<core::Averaging, std::string_view>, 2> kAveragings{{
    {core::Averaging::Nodal, "Nodal"},
    {core::Averaging::Element, "Element"},
}};
// REQ-035-10.
constexpr std::array<std::pair<core::ShellSide, std::string_view>, 3> kShellSides{{
    {core::ShellSide::Top, "Top"},
    {core::ShellSide::Middle, "Middle"},
    {core::ShellSide::Bottom, "Bottom"},
}};
// REQ-025-23.
constexpr std::array<std::pair<CutAxis, std::string_view>, 7> kCutAxes{{
    {CutAxis::Off, "Off"},
    {CutAxis::X, "X"},
    {CutAxis::Y, "Y"},
    {CutAxis::Z, "Z"},
    {CutAxis::UcsX, "UcsX"},
    {CutAxis::UcsY, "UcsY"},
    {CutAxis::UcsZ, "UcsZ"},
}};
constexpr std::array<std::pair<ResultQuantity, std::string_view>, core::kResultQuantityCount>
    kQuantities{{
        {ResultQuantity::Ux, "Ux"},
        {ResultQuantity::Uy, "Uy"},
        {ResultQuantity::Uz, "Uz"},
        {ResultQuantity::UMagnitude, "UMagnitude"},
        {ResultQuantity::Rx, "Rx"},
        {ResultQuantity::Ry, "Ry"},
        {ResultQuantity::Rz, "Rz"},
        {ResultQuantity::N, "N"},
        {ResultQuantity::Vy, "Vy"},
        {ResultQuantity::Vz, "Vz"},
        {ResultQuantity::T, "T"},
        {ResultQuantity::My, "My"},
        {ResultQuantity::Mz, "Mz"},
        {ResultQuantity::Sxx, "Sxx"},
        {ResultQuantity::Syy, "Syy"},
        {ResultQuantity::Sxy, "Sxy"},
        {ResultQuantity::Szz, "Szz"},
        {ResultQuantity::S1, "S1"},
        {ResultQuantity::S2, "S2"},
        {ResultQuantity::S3, "S3"},
        {ResultQuantity::VonMises, "VonMises"},
        {ResultQuantity::Tresca, "Tresca"},
        {ResultQuantity::Exx, "Exx"},
        {ResultQuantity::Eyy, "Eyy"},
        {ResultQuantity::Gxy, "Gxy"},
        {ResultQuantity::Ezz, "Ezz"},
        {ResultQuantity::Syz, "Syz"},
        {ResultQuantity::Szx, "Szx"},
        {ResultQuantity::Gyz, "Gyz"},
        {ResultQuantity::Gzx, "Gzx"},
        {ResultQuantity::Nxx, "Nxx"},
        {ResultQuantity::Nyy, "Nyy"},
        {ResultQuantity::Nxy, "Nxy"},
        {ResultQuantity::Mxx, "Mxx"},
        {ResultQuantity::Myy, "Myy"},
        {ResultQuantity::Mxy, "Mxy"},
        {ResultQuantity::Vxz, "Vxz"},
        {ResultQuantity::Vyz, "Vyz"},
    }};

template <typename E>
std::string nameOf(Names<E> names, E value)
{
    for (const auto& [e, name] : names) {
        if (e == value) {
            return std::string(name);
        }
    }
    return std::string(names.front().second);
}

// --- Reading, each value with its default -------------------------------------------

// The member `key` of `object`, or null.
const Json& member(const Json& object, std::string_view key)
{
    static const Json kNull;
    if (!object.is_object()) {
        return kNull;
    }
    const auto found = object.find(key);
    return found == object.end() ? kNull : *found;
}

void read(const Json& value, bool& out)
{
    if (value.is_boolean()) {
        out = value.get<bool>();
    }
}

void read(const Json& value, double& out)
{
    if (value.is_number()) {
        const auto number = value.get<double>();
        if (std::isfinite(number)) {
            out = number;
        }
    }
}

void read(const Json& value, int& out)
{
    if (value.is_number_integer()) {
        const auto number = value.get<std::int64_t>();
        if (number >= std::numeric_limits<int>::min() &&
            number <= std::numeric_limits<int>::max()) {
            out = static_cast<int>(number);
        }
    }
}

template <typename E>
void read(const Json& value, Names<E> names, E& out)
{
    if (!value.is_string()) {
        return;
    }
    const auto& text = value.get_ref<const std::string&>();
    for (const auto& [e, name] : names) {
        if (name == text) {
            out = e;
            return;
        }
    }
}

template <typename E, std::size_t N>
void read(const Json& value, const std::array<std::pair<E, std::string_view>, N>& names, E& out)
{
    read(value, Names<E>(names), out);
}

Json settingsJson(const ResultDisplaySettings& s)
{
    return Json{
        {"quantity", nameOf<ResultQuantity>(kQuantities, s.quantity)},
        {"colored", s.colored},
        {"scaleMode", nameOf<ScaleMode>(kScaleModes, s.scaleMode)},
        {"userScale", s.userScale},
        {"deformed", s.deformed},
        {"original", s.original},
        {"rangeFixed", s.rangeFixed},
        {"rangeMin", s.rangeMin},
        {"rangeMax", s.rangeMax},
        {"bands", s.bands},
        {"reactions", s.reactions},
        {"extremes", s.extremes},
        {"playing", s.playing},
        {"period", s.period},
        {"diagram", s.diagram ? Json(nameOf<ResultQuantity>(kQuantities, *s.diagram)) : Json()},
        {"diagramScaleMode", nameOf<ScaleMode>(kScaleModes, s.diagramScaleMode)},
        {"diagramUserScale", s.diagramUserScale},
        {"diagramLabels", s.diagramLabels},
        {"averaging", nameOf<core::Averaging>(kAveragings, s.averaging)},
        {"shellSide", nameOf<core::ShellSide>(kShellSides, s.side)},
        {"cutAxis", nameOf<CutAxis>(kCutAxes, s.cutAxis)},
        {"cutPosition", s.cutPosition},
        {"cutFlipped", s.cutFlipped},
    };
}

ResultDisplaySettings settingsFrom(const Json& json)
{
    ResultDisplaySettings s;
    read(member(json, "quantity"), kQuantities, s.quantity);
    read(member(json, "colored"), s.colored);
    read(member(json, "scaleMode"), kScaleModes, s.scaleMode);
    read(member(json, "userScale"), s.userScale);
    read(member(json, "deformed"), s.deformed);
    read(member(json, "original"), s.original);
    read(member(json, "rangeFixed"), s.rangeFixed);
    read(member(json, "rangeMin"), s.rangeMin);
    read(member(json, "rangeMax"), s.rangeMax);
    read(member(json, "bands"), s.bands);
    read(member(json, "reactions"), s.reactions);
    read(member(json, "extremes"), s.extremes);
    read(member(json, "playing"), s.playing);
    read(member(json, "period"), s.period);
    const Json& diagram = member(json, "diagram");
    if (diagram.is_string()) {
        // Only a known name: an unknown one, or null, is no diagram.
        for (const auto& [quantity, name] : kQuantities) {
            if (name == diagram.get_ref<const std::string&>()) {
                s.diagram = quantity;
            }
        }
    }
    read(member(json, "diagramScaleMode"), kScaleModes, s.diagramScaleMode);
    read(member(json, "diagramUserScale"), s.diagramUserScale);
    read(member(json, "diagramLabels"), s.diagramLabels);
    read(member(json, "averaging"), kAveragings, s.averaging);
    read(member(json, "shellSide"), kShellSides, s.side);
    read(member(json, "cutAxis"), kCutAxes, s.cutAxis);
    read(member(json, "cutPosition"), s.cutPosition);
    s.cutPosition = std::clamp(s.cutPosition, 0.0, 1.0);
    read(member(json, "cutFlipped"), s.cutFlipped);
    return s;
}

} // namespace

Json toJson(const ViewState& state)
{
    Json results{{"shown", state.resultsShown},
                 {"sections", state.sectionsShown},
                 {"mode", state.mode},
                 {"settings", settingsJson(state.settings)}};
    if (state.result) {
        results["item"] = static_cast<std::uint64_t>(*state.result);
    }
    return Json{
        {"camera",
         {{"target", {state.target.x(), state.target.y(), state.target.z()}},
          {"yaw", state.yaw},
          {"pitch", state.pitch},
          {"distance", state.distance},
          {"twist", state.twist},
          {"projection", nameOf<render::Projection>(kProjections, state.projection)}}},
        {"display",
         {{"mode", nameOf<render::DisplayMode>(kDisplayModes, state.display)},
          {"color", nameOf<render::ColorMode>(kColorModes, state.color)},
          {"dimensions", state.dimensions},
          {"nodes", state.nodes},
          {"grid", state.grid},
          {"axes", state.axes}}},
        {"results", std::move(results)},
    };
}

ViewState viewStateFrom(const Json& json)
{
    ViewState state;

    const Json& camera = member(json, "camera");
    const Json& target = member(camera, "target");
    if (target.is_array() && target.size() == 3) {
        render::Vec3 point = state.target;
        bool valid = true;
        for (std::size_t k = 0; k < 3; ++k) {
            double value = std::numeric_limits<double>::quiet_NaN();
            read(target[k], value);
            valid = valid && std::isfinite(value);
            point[static_cast<Eigen::Index>(k)] = value;
        }
        if (valid) {
            state.target = point;
        }
    }
    read(member(camera, "yaw"), state.yaw);
    read(member(camera, "pitch"), state.pitch);
    read(member(camera, "distance"), state.distance);
    read(member(camera, "twist"), state.twist);
    read(member(camera, "projection"), kProjections, state.projection);

    const Json& display = member(json, "display");
    read(member(display, "mode"), kDisplayModes, state.display);
    read(member(display, "color"), kColorModes, state.color);
    const Json& dimensions = member(display, "dimensions");
    if (dimensions.is_array() && dimensions.size() == 4) {
        for (std::size_t k = 0; k < 4; ++k) {
            read(dimensions[k], state.dimensions.at(k));
        }
    }
    read(member(display, "nodes"), state.nodes);
    read(member(display, "grid"), state.grid);
    read(member(display, "axes"), state.axes);

    const Json& results = member(json, "results");
    read(member(results, "shown"), state.resultsShown);
    read(member(results, "sections"), state.sectionsShown);
    const Json& item = member(results, "item");
    if (item.is_number_unsigned()) {
        state.result = static_cast<setup::ItemId>(item.get<std::uint64_t>());
    }
    read(member(results, "mode"), state.mode);
    state.mode = std::max(state.mode, 0);
    state.settings = settingsFrom(member(results, "settings"));
    return state;
}

void readViewport(const render::Viewport& viewport, ViewState& state)
{
    const render::Camera& camera = viewport.camera();
    state.target = camera.target();
    state.yaw = camera.yaw();
    state.pitch = camera.pitch();
    state.distance = camera.distance();
    state.twist = camera.twist();
    state.projection = camera.projection();
    const render::DisplayOptions& options = viewport.displayOptions();
    state.display = options.mode;
    state.color = options.color;
    state.dimensions = options.dimensionVisible;
    state.nodes = options.showNodes;
    state.grid = viewport.isGridVisible();
    state.axes = viewport.isAxesVisible();
}

void applyToViewport(const ViewState& state, render::Viewport& viewport)
{
    render::Camera pose = viewport.camera();
    pose.setProjection(state.projection);
    pose.setPose(state.target, state.yaw, state.pitch, state.distance, state.twist);
    viewport.setCamera(pose);
    viewport.setDisplayMode(state.display);
    viewport.setColorMode(state.color);
    for (int dimension = 0; dimension < 4; ++dimension) {
        viewport.setDimensionVisible(dimension,
                                     state.dimensions.at(static_cast<std::size_t>(dimension)));
    }
    viewport.setNodesShown(state.nodes);
    viewport.setGridVisible(state.grid);
    viewport.setAxesVisible(state.axes);
}

} // namespace fem::app
