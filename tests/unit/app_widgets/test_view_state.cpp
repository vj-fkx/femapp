// Feature 014 (T15): the view saved with the project (REQ-014-12; AC-7):
// to JSON and back, the defaults of a partial view, and the camera and the
// display options on a viewport, on the offscreen platform.

#include "view_state.hpp"
#include "widgets_application.hpp"

#include <fem/render/viewport.hpp>

#include <QApplication>

#include <catch2/catch_test_macros.hpp>

#include <array>
#include <memory>
#include <optional>

namespace {

using fem::app::ScaleMode;
using fem::app::ViewState;
using fem::app::viewStateFrom;
using fem::core::ResultQuantity;
using Json = nlohmann::json;
namespace render = fem::render;

void ensureApplication()
{
    fem::app::test::ensureWidgetsApplication();
}

// Every value away from its default.
ViewState changedState()
{
    ViewState s;
    s.target = render::Vec3(1.25, -3.5, 0.1);
    s.yaw = 0.3;
    s.pitch = -0.2;
    s.distance = 17.0 / 3.0;
    s.projection = render::Projection::Perspective;
    s.display = render::DisplayMode::Wireframe;
    s.color = render::ColorMode::ByGroup;
    s.dimensions = {false, true, false, true};
    s.nodes = false;
    s.grid = true;
    s.axes = false;
    s.resultsShown = true;
    s.sectionsShown = true;
    s.result = static_cast<fem::setup::ItemId>(42);
    s.mode = 2;
    s.settings.quantity = ResultQuantity::Mz;
    s.settings.colored = false;
    s.settings.scaleMode = ScaleMode::User;
    s.settings.userScale = 0.1;
    s.settings.deformed = false;
    s.settings.original = true;
    s.settings.rangeFixed = true;
    s.settings.rangeMin = -2.5;
    s.settings.rangeMax = 1.0 / 3.0;
    s.settings.bands = 7;
    s.settings.reactions = false;
    s.settings.extremes = false;
    s.settings.playing = true;
    s.settings.period = 3.5;
    s.settings.diagram = ResultQuantity::Vy;
    s.settings.diagramScaleMode = ScaleMode::Real;
    s.settings.diagramUserScale = 0.7;
    s.settings.diagramLabels = false;
    s.settings.averaging = fem::core::Averaging::Element; // REQ-024-18
    s.settings.cutAxis = fem::app::CutAxis::UcsY;         // REQ-025-23
    s.settings.side = fem::core::ShellSide::Bottom;       // REQ-035-10
    s.settings.cutPosition = 0.375;
    s.settings.cutFlipped = true;
    return s;
}

// Equal field by field, the numbers in bits.
void checkSame(const ViewState& a, const ViewState& b)
{
    CHECK(a.target == b.target);
    CHECK(a.yaw == b.yaw);
    CHECK(a.pitch == b.pitch);
    CHECK(a.distance == b.distance);
    CHECK(a.projection == b.projection);
    CHECK(a.display == b.display);
    CHECK(a.color == b.color);
    CHECK(a.dimensions == b.dimensions);
    CHECK(a.nodes == b.nodes);
    CHECK(a.grid == b.grid);
    CHECK(a.axes == b.axes);
    CHECK(a.resultsShown == b.resultsShown);
    CHECK(a.sectionsShown == b.sectionsShown);
    CHECK(a.result == b.result);
    CHECK(a.mode == b.mode);
    const auto& s = a.settings;
    const auto& t = b.settings;
    CHECK(s.quantity == t.quantity);
    CHECK(s.colored == t.colored);
    CHECK(s.scaleMode == t.scaleMode);
    CHECK(s.userScale == t.userScale);
    CHECK(s.deformed == t.deformed);
    CHECK(s.original == t.original);
    CHECK(s.rangeFixed == t.rangeFixed);
    CHECK(s.rangeMin == t.rangeMin);
    CHECK(s.rangeMax == t.rangeMax);
    CHECK(s.bands == t.bands);
    CHECK(s.reactions == t.reactions);
    CHECK(s.extremes == t.extremes);
    CHECK(s.playing == t.playing);
    CHECK(s.period == t.period);
    CHECK(s.diagram == t.diagram);
    CHECK(s.diagramScaleMode == t.diagramScaleMode);
    CHECK(s.diagramUserScale == t.diagramUserScale);
    CHECK(s.diagramLabels == t.diagramLabels);
    CHECK(s.averaging == t.averaging);
    CHECK(s.cutAxis == t.cutAxis);
    CHECK(s.side == t.side);
    CHECK(s.cutPosition == t.cutPosition);
    CHECK(s.cutFlipped == t.cutFlipped);
}

} // namespace

TEST_CASE("a view goes to JSON and back the same", "[app][view]")
{
    const ViewState state = changedState();
    checkSame(viewStateFrom(fem::app::toJson(state)), state);
    // Through the text too, as the readable project file keeps it.
    checkSame(viewStateFrom(Json::parse(fem::app::toJson(state).dump())), state);
    // And the default one.
    checkSame(viewStateFrom(fem::app::toJson(ViewState{})), ViewState{});
}

TEST_CASE("a missing or wrong key of the view takes the default", "[app][view]")
{
    const ViewState defaults;
    checkSame(viewStateFrom(Json::object()), defaults);
    checkSame(viewStateFrom(Json()), defaults);
    checkSame(viewStateFrom(Json::array({1, 2})), defaults);

    // An older view with the camera only.
    ViewState expected = defaults;
    expected.yaw = 0.5;
    checkSame(viewStateFrom(Json{{"camera", {{"yaw", 0.5}}}}), expected);

    // Wrong types and unknown names: the defaults, key by key.
    const Json wrong{
        {"camera", {{"target", {1, "two", 3}}, {"pitch", "high"}, {"projection", "Fisheye"}}},
        {"display", {{"mode", 3}, {"dimensions", {true, false}}, {"grid", "yes"}}},
        {"results",
         {{"shown", 1},
          {"item", -4},
          {"mode", 2.5},
          {"settings",
           {{"quantity", "Q"}, {"bands", "many"}, {"diagram", "Q"}, {"userScale", nullptr}}}}}};
    checkSame(viewStateFrom(wrong), defaults);

    // No diagram is written as null and read back as none.
    ViewState none = changedState();
    none.settings.diagram.reset();
    const Json json = fem::app::toJson(none);
    CHECK(json.at("results").at("settings").at("diagram").is_null());
    CHECK_FALSE(viewStateFrom(json).settings.diagram.has_value());
    // A negative mode is the first.
    CHECK(viewStateFrom(Json{{"results", {{"mode", -3}}}}).mode == 0);

    // REQ-025-23: an unknown cut axis is off; the position is a fraction.
    const auto cut = [](const Json& settings) {
        return viewStateFrom(Json{{"results", {{"settings", settings}}}}).settings;
    };
    CHECK(cut(Json{{"cutAxis", "W"}}).cutAxis == fem::app::CutAxis::Off);
    CHECK(cut(Json{{"cutPosition", 1.5}}).cutPosition == 1.0);
    CHECK(cut(Json{{"cutPosition", -2.0}}).cutPosition == 0.0);
}

TEST_CASE("the view goes on the viewport and comes back the same", "[app][view]")
{
    ensureApplication();
    render::Viewport viewport;
    viewport.resize(640, 480);

    const ViewState state = changedState();
    fem::app::applyToViewport(state, viewport);
    CHECK(viewport.camera().target() == state.target);
    CHECK(viewport.camera().yaw() == state.yaw);
    CHECK(viewport.projection() == render::Projection::Perspective);
    CHECK(viewport.displayOptions().mode == render::DisplayMode::Wireframe);
    CHECK(viewport.isGridVisible());

    ViewState read;
    fem::app::readViewport(viewport, read);
    // The viewport has the camera and the display; the rest stays as read
    // had it.
    ViewState expected = state;
    expected.resultsShown = read.resultsShown;
    expected.sectionsShown = read.sectionsShown;
    expected.result = read.result;
    expected.mode = read.mode;
    expected.settings = read.settings;
    checkSame(read, expected);

    // And back to the defaults.
    fem::app::applyToViewport(ViewState{}, viewport);
    ViewState again;
    fem::app::readViewport(viewport, again);
    checkSame(again, ViewState{});
}
