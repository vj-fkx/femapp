#pragma once

// Feature 014 (design §5.5; REQ-014-12): the view saved with the project:
// the camera, the display options and the result shown, as the JSON object
// the project file keeps for the app.

#include "result_display_settings.hpp"

#include <fem/render/camera.hpp>
#include <fem/render/display_options.hpp>
#include <fem/setup/document.hpp>

#include <nlohmann/json.hpp>

#include <array>
#include <optional>

namespace fem::render {
class Viewport;
} // namespace fem::render

namespace fem::app {

struct ViewState
{
    // The camera; the defaults are those of a new one.
    render::Vec3 target = render::Camera().target();
    double yaw = render::Camera().yaw();
    double pitch = render::Camera().pitch();
    double distance = render::Camera().distance();
    double twist = 0.0; // REQ-019-10: of a plan view; none in an older file
    render::Projection projection = render::Camera().projection();
    // The display of the mesh (REQ-004-11, 14, 16, 34) and the grid and
    // axes (REQ-002-26).
    render::DisplayMode display = render::DisplayMode::ShadedWithEdges;
    render::ColorMode color = render::ColorMode::ByDimension;
    std::array<bool, 4> dimensions = {true, true, true, true};
    bool nodes = true;
    bool grid = false;
    bool axes = true;
    // The results (012, 013): shown or not, the sections, the result chosen
    // and its mode, and the options of the display.
    bool resultsShown = false;
    bool sectionsShown = false;
    std::optional<setup::ItemId> result;
    int mode = 0;
    ResultDisplaySettings settings;
};

[[nodiscard]] nlohmann::json toJson(const ViewState& state);
// A key that is missing, or of another type or value, takes the default:
// an older or partial view still opens.
[[nodiscard]] ViewState viewStateFrom(const nlohmann::json& json);

// The part of the view the viewport holds: the camera and the display
// options. MainWindow adds the results and keeps its menus in step.
void readViewport(const render::Viewport& viewport, ViewState& state);
void applyToViewport(const ViewState& state, render::Viewport& viewport);

} // namespace fem::app
