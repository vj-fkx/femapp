// Feature 012 (design §5.7): the options of the display of a result.

#include "frame_document.hpp"
#include "result_display_settings.hpp"
#include "transient_results.hpp"

#include <fem/setup/editing.hpp>
#include <fem/setup/units.hpp>

#include <QLocale>

#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cmath>
#include <optional>
#include <stdexcept>
#include <utility>
#include <variant>
#include <vector>

namespace {

namespace s = fem::setup;
using fem::core::ResultQuantity;

s::AnalysisResult resultOf(s::AnalysisType type)
{
    s::AnalysisResult result;
    result.settings.type = type;
    return result;
}

fem::core::FieldSamples field(double min, double max)
{
    fem::core::FieldSamples f;
    f.min = {.value = min, .sample = 0};
    f.max = {.value = max, .sample = 1};
    return f;
}

} // namespace

// REQ-012-09: a buckling mode offers no forces; asked for one, |u|.
TEST_CASE("the quantities of a result", "[app][result][display]")
{
    const s::AnalysisResult linear = resultOf(s::AnalysisType::Linear);
    const s::AnalysisResult second = resultOf(s::AnalysisType::SecondOrder);
    const s::AnalysisResult buckling = resultOf(s::AnalysisType::Buckling);
    CHECK(fem::app::quantitiesOf(linear).size() == 13);
    CHECK(fem::app::quantitiesOf(second).size() == 13);
    const auto modes = fem::app::quantitiesOf(buckling);
    CHECK(modes.size() == 7);
    CHECK(std::ranges::none_of(modes, [](ResultQuantity q) { return fem::core::isForce(q); }));
    CHECK(fem::app::shownQuantity(buckling, ResultQuantity::Mz) == ResultQuantity::UMagnitude);
    CHECK(fem::app::shownQuantity(buckling, ResultQuantity::Uy) == ResultQuantity::Uy);
    CHECK(fem::app::shownQuantity(linear, ResultQuantity::Mz) == ResultQuantity::Mz);
    CHECK(fem::app::isModeShape(buckling));
    CHECK_FALSE(fem::app::isModeShape(second));
}

// REQ-012-11, 19: names, units and titles.
TEST_CASE("the names and units of the quantities", "[app][result][display]")
{
    CHECK(fem::app::quantityName(ResultQuantity::UMagnitude) == QStringLiteral("|u|"));
    CHECK(fem::app::quantityName(ResultQuantity::Rz) == QString::fromUtf8("θz"));
    CHECK(fem::app::quantityName(ResultQuantity::Mz) == QStringLiteral("Mz"));
    CHECK(fem::app::quantityUnit(ResultQuantity::Uy) == s::quantity::kLength);
    CHECK(fem::app::quantityUnit(ResultQuantity::Vz) == s::quantity::kForce);
    CHECK(fem::app::quantityUnit(ResultQuantity::T) == s::quantity::kMoment);
    CHECK(fem::app::quantityUnit(ResultQuantity::Rx) == s::quantity::kNone);
    const s::UnitSystem units = s::UnitSystem::KilonewtonMetre;
    CHECK(fem::app::quantityTitle(ResultQuantity::Mz, units, false) ==
          QStringLiteral("Mz [%1]").arg(
              QString::fromStdString(s::unitLabel(units, s::quantity::kMoment))));
    CHECK(fem::app::quantityTitle(ResultQuantity::Rz, units, false) ==
          QString::fromUtf8("θz [rad]"));
    CHECK(fem::app::quantityTitle(ResultQuantity::Ux, units, true) ==
          QStringLiteral("u (normalized)"));
}

// REQ-012-19: the format of the tables and of the viewport.
TEST_CASE("the format of the numbers of a result", "[app][result][display]")
{
    CHECK(fem::app::formatResult(12.5) == QLocale().toString(12.5, 'g', 6));
    CHECK(fem::app::formatResult(-0.000123456789) == QLocale().toString(-0.000123456789, 'g', 6));
    CHECK(fem::app::formatResult(1234567.0) == QLocale().toString(1234567.0, 'g', 6));
}

// REQ-012-06, 07, 11, 12, 15: the options of the frames.
TEST_CASE("the frame options of a result", "[app][result][display]")
{
    using fem::app::ScaleMode;
    fem::app::ResultDisplaySettings settings;
    SECTION("the factor: automatic, the user's, real")
    {
        CHECK(fem::app::displayFor(settings, field(0, 1), 250.0, false).scale == 250.0);
        settings.scaleMode = ScaleMode::User;
        settings.userScale = 40.0;
        CHECK(fem::app::displayFor(settings, field(0, 1), 250.0, false).scale == 40.0);
        settings.scaleMode = ScaleMode::Real;
        CHECK(fem::app::displayFor(settings, field(0, 1), 250.0, false).scale == 1.0);
    }
    SECTION("the range: the extremes, the user's, an empty one widened")
    {
        auto display = fem::app::displayFor(settings, field(-3.0, 7.0), 1.0, false);
        CHECK(display.min == -3.0);
        CHECK(display.max == 7.0);
        settings.rangeFixed = true;
        settings.rangeMin = 0.0;
        settings.rangeMax = 5.0;
        display = fem::app::displayFor(settings, field(-3.0, 7.0), 1.0, false);
        CHECK(display.min == 0.0);
        CHECK(display.max == 5.0);
        settings.rangeFixed = false;
        display = fem::app::displayFor(settings, field(4.0, 4.0), 1.0, false);
        CHECK(display.min == 3.0);
        CHECK(display.max == 5.0);
        display = fem::app::displayFor(settings, field(0.0, 0.0), 1.0, false);
        CHECK(display.min == -1.0);
        CHECK(display.max == 1.0);
    }
    SECTION("the rest is passed on; the animation follows the kind of result")
    {
        settings.deformed = false;
        settings.original = true;
        settings.colored = false;
        settings.bands = 7;
        settings.playing = true;
        settings.period = 3.0;
        auto display = fem::app::displayFor(settings, field(0, 1), 1.0, false);
        CHECK_FALSE(display.deformed);
        CHECK(display.original);
        CHECK_FALSE(display.colored);
        CHECK(display.bands == 7);
        CHECK(display.playing);
        CHECK(display.period == 3.0);
        CHECK(display.animation == fem::render::Animation::Static);
        display = fem::app::displayFor(settings, field(0, 1), 1.0, true);
        CHECK(display.animation == fem::render::Animation::Mode);
    }
}

namespace {

// The frame of the 010, analysed, and what the texts are made from.
struct Shown
{
    fem::setup::test::Frame frame;
    fem::setup::test::Setup setup;
    s::MeshContext mesh;
    std::optional<s::AnalysisResult> result;
    fem::core::ResultFields fields;
    fem::core::ShapeSamples shape;
    fem::core::FieldSamples field;
};

const s::AnalysisResult& got(const Shown& a)
{
    if (!a.result) {
        throw std::logic_error("no result");
    }
    return *a.result;
}

void show(Shown& a, s::AnalysisType type, ResultQuantity quantity, bool spanLoad = false)
{
    fem::setup::test::drawFrame(a.frame);
    fem::setup::test::prepare(a.setup, a.frame);
    if (spanLoad) {
        // A uniform load on the beams of the top floor: extremes in the span.
        s::Document& d = a.setup.document;
        fem::setup::test::added(
            d, s::addItem(
                   d, s::LoadItem{
                          .id = {},
                          .loadCase = a.setup.loadCase,
                          .targets = fem::setup::test::entities({a.frame.bars[8], a.frame.bars[9]}),
                          .action = fem::core::DistributedLoad{.elements = {},
                                                               .startValue = {0.0, -6.0, 0.0},
                                                               .endValue = {0.0, -6.0, 0.0}}}));
    }
    s::AnalysisSettings settings;
    settings.type = type;
    a.setup.document.apply(s::changeAnalysis(a.setup.document, settings));
    a.mesh = fem::setup::test::meshOf(a.frame.drawing);
    a.result = s::runCase(a.setup.document, a.frame.drawing, a.mesh, a.setup.loadCase, {}).result;
    REQUIRE(a.result.has_value());
    const s::AnalysisResult& result = got(a);
    if (const auto* modes = std::get_if<fem::core::BucklingResult>(&result.data)) {
        REQUIRE_FALSE(modes->modes.empty());
        a.fields = fem::core::fieldsOf(result.mesh, modes->modes.front());
    } else {
        const fem::core::StaticResult* solved = fem::setup::staticOf(result);
        REQUIRE(solved != nullptr);
        a.fields = fem::core::fieldsOf(*solved);
    }
    a.shape = fem::core::sampleShape(a.fields, {.perBeam = 5, .threads = 0, .frames = true});
    a.field = fem::core::sampleField(a.fields, a.shape, quantity);
}

const fem::render::ResultLegend& legendOf(const fem::render::ResultAnnotations& out)
{
    if (!out.legend) {
        throw std::logic_error("no legend");
    }
    return *out.legend;
}

fem::app::AnnotationInput inputOf(const Shown& a)
{
    fem::app::AnnotationInput in;
    in.result = &got(a);
    in.fields = &a.fields;
    in.shape = &a.shape;
    in.field = &a.field;
    in.units = a.setup.document.units();
    in.display = fem::app::displayFor(in.settings, a.field, 25.0, fem::app::isModeShape(got(a)));
    in.caseName = QStringLiteral("lateral (linear)");
    return in;
}

std::vector<fem::render::ResultLabel> labelsOf(const fem::render::ResultAnnotations& out,
                                               fem::render::ResultLabel::Kind kind)
{
    std::vector<fem::render::ResultLabel> labels;
    std::ranges::copy_if(out.labels, std::back_inserter(labels),
                         [&](const auto& l) { return l.kind == kind; });
    return labels;
}

QString unitOf(const Shown& a, s::Quantity quantity)
{
    return QString::fromStdString(s::unitLabel(a.setup.document.units(), quantity));
}

} // namespace

// REQ-012-16, 19, AC-5: the reactions of the frame, with their values and
// the units of the document; they balance the load.
TEST_CASE("the reactions of a result as texts", "[app][result][display]")
{
    using Kind = fem::render::ResultLabel::Kind;
    Shown a;
    show(a, s::AnalysisType::Linear, ResultQuantity::Mz);
    const fem::core::StaticResult* solved = fem::setup::staticOf(got(a));
    REQUIRE(solved != nullptr);
    const fem::render::ResultAnnotations out = fem::app::annotationsFor(inputOf(a));
    const auto reactions = labelsOf(out, Kind::Reaction);
    REQUIRE(reactions.size() == got(a).supported.size());
    Eigen::Vector3d sum = Eigen::Vector3d::Zero();
    for (std::size_t i = 0; i < reactions.size(); ++i) {
        const auto node = static_cast<std::size_t>(got(a).supported[i]);
        const Eigen::Vector3d r = solved->reactions[node];
        sum += r;
        CHECK(reactions[i].at == got(a).mesh->nodeCoordinates(got(a).supported[i]));
        const QString text = reactions[i].text;
        CAPTURE(text.toStdString());
        CHECK(
            text.contains(QStringLiteral("Fx = %1 %2")
                              .arg(fem::app::formatResult(r.x()), unitOf(a, s::quantity::kForce))));
        CHECK(
            text.contains(QStringLiteral("Fy = %1 %2")
                              .arg(fem::app::formatResult(r.y()), unitOf(a, s::quantity::kForce))));
        CHECK(text.contains(QStringLiteral("Mz = %1 %2")
                                .arg(fem::app::formatResult(solved->reactionMoments[node].z()),
                                     unitOf(a, s::quantity::kMoment))));
        // A 2D frame: nothing out of its plane.
        CHECK_FALSE(text.contains(QStringLiteral("Fz")));
        CHECK_FALSE(text.contains(QStringLiteral("Mx")));
    }
    CHECK((sum + solved->appliedForce).norm() <= 1e-9 * solved->appliedForce.norm());
    // Turned off: none.
    fem::app::AnnotationInput in = inputOf(a);
    in.settings.reactions = false;
    CHECK(labelsOf(fem::app::annotationsFor(in), Kind::Reaction).empty());
}

// REQ-012-11, 17: the legend and the extremes of the quantity colored.
TEST_CASE("the legend and the extremes of a result", "[app][result][display]")
{
    using Kind = fem::render::ResultLabel::Kind;
    Shown a;
    show(a, s::AnalysisType::Linear, ResultQuantity::Mz);
    const fem::app::AnnotationInput in = inputOf(a);
    const fem::render::ResultAnnotations out = fem::app::annotationsFor(in);
    REQUIRE(out.legend.has_value());
    CHECK(legendOf(out).title ==
          fem::app::quantityTitle(ResultQuantity::Mz, a.setup.document.units(), false));
    CHECK(legendOf(out).min == a.field.min.value);
    CHECK(legendOf(out).max == a.field.max.value);
    REQUIRE(legendOf(out).ticks.size() == 6);
    CHECK(legendOf(out).ticks.front().second == fem::app::formatResult(a.field.min.value));
    const auto extremes = labelsOf(out, Kind::Extreme);
    REQUIRE(extremes.size() == 2);
    const std::uint32_t top = a.field.max.sample;
    CHECK(extremes[0].at == a.shape.positions[top]);
    CHECK(extremes[0].text.startsWith(
        QStringLiteral("max Mz = %1 %2")
            .arg(fem::app::formatResult(a.field.max.value), unitOf(a, s::quantity::kMoment))));
    // Where: a node, or a bar and its x, by its external id.
    const fem::core::Station& station = a.shape.stations[top];
    CHECK((extremes[0].text.contains(QStringLiteral("node")) ||
           extremes[0].text.contains(QStringLiteral("bar"))));
    if (station.node < 0) {
        CHECK(extremes[0].text.contains(
            QStringLiteral("x = %1").arg(fem::app::formatResult(station.x))));
    }
    CHECK(extremes[1].text.startsWith(QStringLiteral("min Mz = ")));
    // Turned off, or no colors: none, and no legend without colors.
    fem::app::AnnotationInput off = in;
    off.settings.extremes = false;
    CHECK(labelsOf(fem::app::annotationsFor(off), Kind::Extreme).empty());
    off = in;
    off.settings.colored = false;
    const auto plain = fem::app::annotationsFor(off);
    CHECK_FALSE(plain.legend.has_value());
    CHECK(labelsOf(plain, Kind::Extreme).empty());
}

// REQ-012-02, 06, 14, AC-4: the headline: the case, the factor, the mode
// with the factor of the core, and the warning.
TEST_CASE("the headline of a result", "[app][result][display]")
{
    Shown a;
    show(a, s::AnalysisType::Buckling, ResultQuantity::UMagnitude);
    fem::app::AnnotationInput in = inputOf(a);
    const auto* modes = std::get_if<fem::core::BucklingResult>(&got(a).data);
    REQUIRE(modes != nullptr);
    fem::render::ResultAnnotations out = fem::app::annotationsFor(in);
    REQUIRE(out.headline.size() == 3);
    CHECK(out.headline[0] == QStringLiteral("lateral (linear)"));
    CHECK(out.headline[1].contains(fem::app::formatResult(25.0)));
    CHECK(out.headline[1].contains(QStringLiteral("auto")));
    CHECK(out.headline[2] ==
          QStringLiteral("Mode 1: factor %1").arg(fem::app::formatResult(modes->modes[0].factor)));
    CHECK_FALSE(out.warning);
    // A buckling mode: no units, no reactions.
    REQUIRE(out.legend.has_value());
    CHECK(legendOf(out).title == QStringLiteral("|u| (normalized)"));
    CHECK(labelsOf(out, fem::render::ResultLabel::Kind::Reaction).empty());
    in.current = false;
    out = fem::app::annotationsFor(in);
    CHECK(out.warning);
    CHECK(out.headline.back().startsWith(QStringLiteral("Out of date")));
}

TEST_CASE("REQ-033-12: a mode of a modal result, in the viewport", "[app][result][display][modal]")
{
    const s::AnalysisResult bare = resultOf(s::AnalysisType::Modal);
    CHECK(fem::app::isModeShape(bare));
    CHECK(fem::app::quantitiesOf(bare).size() == 7);
    CHECK(fem::app::shownQuantity(bare, ResultQuantity::Mz) == ResultQuantity::UMagnitude);
    fem::app::ResultDisplaySettings settings;
    settings.diagram = ResultQuantity::Mz;
    CHECK_FALSE(fem::app::shownDiagram(bare, settings).has_value());

    Shown a;
    show(a, s::AnalysisType::Linear, ResultQuantity::UMagnitude);
    fem::app::AnnotationInput in = inputOf(a);
    s::AnalysisResult result = got(a);
    fem::core::ModalResult modal;
    modal.modes.resize(2);
    modal.modes[1].frequency = 12.34;
    result.settings.type = s::AnalysisType::Modal;
    result.data = std::move(modal);
    in.result = &result;
    in.mode = 1;
    in.query =
        fem::render::ResultPick{.element = a.shape.bars.front().element,
                                .station = {.x = 0.5, .side = fem::core::Side::After, .node = -1},
                                .node = -1};
    in.display = fem::app::displayFor(in.settings, a.field, 25.0, fem::app::isModeShape(result));
    CHECK(in.display.animation == fem::render::Animation::Mode);
    fem::render::ResultAnnotations out = fem::app::annotationsFor(in);
    REQUIRE(out.headline.size() == 3);
    CHECK(out.headline[2] == QStringLiteral("Mode 2: %1 Hz").arg(fem::app::formatResult(12.34)));
    CHECK(legendOf(out).title == QStringLiteral("|u| (normalized)"));
    CHECK(labelsOf(out, fem::render::ResultLabel::Kind::Reaction).empty());
    const auto queries = labelsOf(out, fem::render::ResultLabel::Kind::Query);
    REQUIRE(queries.size() == 1);
    CHECK(queries[0].text.endsWith(QLatin1Char(')'))); // u without its unit
    in.mode = 0;
    out = fem::app::annotationsFor(in);
    CHECK(out.headline[2] == QStringLiteral("Mode 1: 0 Hz"));
}

// REQ-012-18, AC-6: the query: where, the value of the core there and the
// displacement.
TEST_CASE("the query of a point of a result", "[app][result][display]")
{
    Shown a;
    show(a, s::AnalysisType::Linear, ResultQuantity::Mz);
    fem::app::AnnotationInput in = inputOf(a);
    const fem::core::SampledBar& bar = a.shape.bars.front();
    const fem::core::Station station{.x = 0.37, .side = fem::core::Side::After, .node = -1};
    in.query = fem::render::ResultPick{.element = bar.element, .station = station, .node = -1};
    const auto out = fem::app::annotationsFor(in);
    const auto queries = labelsOf(out, fem::render::ResultLabel::Kind::Query);
    REQUIRE(queries.size() == 1);
    const double value = fem::core::valueAt(a.fields, bar.element, station, ResultQuantity::Mz);
    const QString text = queries.front().text;
    CAPTURE(text.toStdString());
    CHECK(text.contains(QStringLiteral("bar %1, x = %2")
                            .arg(got(a).mesh->elementId(bar.element))
                            .arg(fem::app::formatResult(0.37))));
    CHECK(text.contains(QStringLiteral("Mz = %1").arg(fem::app::formatResult(value))));
    CHECK(queries.front().at == fem::core::positionAt(a.fields, bar.element, station));
    CHECK(queries.front().displacement ==
          fem::core::displacementAt(a.fields, bar.element, station));
    // A node.
    in.query = fem::render::ResultPick{.element = bar.element,
                                       .station = a.shape.stations[bar.first],
                                       .node = got(a).mesh->elementNodes(bar.element)[0]};
    const auto node = labelsOf(fem::app::annotationsFor(in), fem::render::ResultLabel::Kind::Query);
    REQUIRE(node.size() == 1);
    CHECK(node.front().text.startsWith(QStringLiteral("node %1").arg(
        got(a).mesh->nodeId(got(a).mesh->elementNodes(bar.element)[0]))));
}

// REQ-013-01: the diagram of a force, none of another quantity or in a
// buckling mode; its factor, automatic or the user's.
TEST_CASE("the diagram options of a result", "[app][result][display][diagram]")
{
    fem::app::ResultDisplaySettings settings;
    const s::AnalysisResult linear = resultOf(s::AnalysisType::Linear);
    const s::AnalysisResult second = resultOf(s::AnalysisType::SecondOrder);
    const s::AnalysisResult buckling = resultOf(s::AnalysisType::Buckling);
    CHECK_FALSE(fem::app::shownDiagram(linear, settings).has_value());
    settings.diagram = ResultQuantity::Mz;
    CHECK(fem::app::shownDiagram(linear, settings) == ResultQuantity::Mz);
    CHECK(fem::app::shownDiagram(second, settings) == ResultQuantity::Mz);
    CHECK_FALSE(fem::app::shownDiagram(buckling, settings).has_value());
    settings.diagram = ResultQuantity::Uy;
    CHECK_FALSE(fem::app::shownDiagram(linear, settings).has_value());

    CHECK(fem::app::diagramDisplayFor(settings, 0.25).scale == 0.25);
    settings.diagramScaleMode = fem::app::ScaleMode::User;
    settings.diagramUserScale = 3.0;
    settings.diagramLabels = false;
    const fem::render::DiagramDisplay user = fem::app::diagramDisplayFor(settings, 0.25);
    CHECK(user.scale == 3.0);
    CHECK_FALSE(user.labels);
}

// REQ-013-05: the labels of the diagram of the 2x2 frame: the values at the
// ends of each bar and the extremes of barExtremes, with the units of the
// document, at the tips of the ordinates, each with its bar.
TEST_CASE("the labels of a force diagram", "[app][result][display][diagram]")
{
    using Kind = fem::render::ResultLabel::Kind;
    Shown a;
    show(a, s::AnalysisType::Linear, ResultQuantity::Mz, true);
    const auto extremes = fem::core::barExtremes(a.fields, a.shape, a.field);
    REQUIRE_FALSE(extremes.empty()); // the loaded beams
    fem::app::DiagramLabelInput in;
    in.result = &got(a);
    in.fields = &a.fields;
    in.shape = &a.shape;
    in.field = &a.field;
    in.extremes = extremes;
    in.settings.diagram = ResultQuantity::Mz;
    in.units = a.setup.document.units();
    const auto labels = fem::app::diagramAnnotations(in);
    REQUIRE(labels.size() == 2 * a.shape.bars.size() + extremes.size());
    const QString unit = QStringLiteral(" ") + unitOf(a, s::quantity::kMoment);
    const fem::core::DiagramAxis axis = fem::core::diagramAxis(ResultQuantity::Mz);
    std::size_t i = 0;
    for (const fem::core::SampledBar& bar : a.shape.bars) {
        const std::size_t first = bar.first;
        const std::size_t last = first + bar.count - 1;
        for (const std::size_t k : {first, last}) {
            const fem::render::ResultLabel& l = labels.at(i++);
            const double value = a.field.values[k];
            CHECK(l.kind == Kind::Diagram);
            CHECK(l.at == a.shape.positions[k]);
            CHECK((l.displacement - value * axis.sign * a.shape.axes[k].col(axis.axis)).norm() <=
                  1e-12 * (1.0 + std::abs(value)));
            CHECK(l.text == fem::app::formatResult(value) + unit);
            const auto ends = l.bar.value_or(
                std::pair{Eigen::Vector3d::Constant(NAN), Eigen::Vector3d::Constant(NAN)});
            CHECK(ends.first == a.shape.positions[first]);
            CHECK(ends.second == a.shape.positions[last]);
        }
    }
    for (const fem::core::BarExtreme& extreme : extremes) {
        const fem::render::ResultLabel& l = labels.at(i++);
        CAPTURE(l.text.toStdString());
        CHECK(l.kind == Kind::Diagram);
        CHECK(l.text == QStringLiteral("%1%2\nx = %3 %4")
                            .arg(fem::app::formatResult(extreme.value), unit,
                                 fem::app::formatResult(extreme.at.x),
                                 unitOf(a, s::quantity::kLength)));
        CHECK((l.at - fem::core::positionAt(a.fields, extreme.element, extreme.at)).norm() <=
              1e-12);
        CHECK(std::abs(l.displacement.norm() - std::abs(extreme.value)) <=
              1e-12 * (1.0 + std::abs(extreme.value)));
        CHECK(l.bar.has_value());
    }
    // A sagging beam: its largest moment inside, beyond those at its ends.
    const auto inside = std::ranges::max_element(
        extremes, {}, [](const fem::core::BarExtreme& e) { return std::abs(e.value); });
    CHECK(inside->at.x > 0.0);

    // Off, no diagram, another quantity or a buckling mode: none.
    fem::app::DiagramLabelInput off = in;
    off.settings.diagramLabels = false;
    CHECK(fem::app::diagramAnnotations(off).empty());
    off = in;
    off.settings.diagram.reset();
    CHECK(fem::app::diagramAnnotations(off).empty());
    off = in;
    off.settings.diagram = ResultQuantity::Vy;
    CHECK(fem::app::diagramAnnotations(off).empty());
    const s::AnalysisResult buckling = resultOf(s::AnalysisType::Buckling);
    off = in;
    off.result = &buckling;
    CHECK(fem::app::diagramAnnotations(off).empty());
}

// REQ-034-06, 15: the instant and its time in the headline; the range of all
// the instants; the values of the instant, with their units.
TEST_CASE("REQ-034-15: an instant of a transient result, in the viewport",
          "[app][result][display][transient]")
{
    Shown a;
    show(a, s::AnalysisType::Linear, ResultQuantity::Mz);
    s::AnalysisResult result = fem::setup::test::transientOf(
        a.setup.document, a.frame.drawing, a.mesh, a.setup.loadCase, {0.0, 1.0, -0.5}, 0.25);
    CHECK_FALSE(fem::app::isModeShape(result));
    CHECK(fem::app::quantitiesOf(result) == fem::app::quantitiesOf(got(a)));
    CHECK(fem::app::shownQuantity(result, ResultQuantity::Mz) == ResultQuantity::Mz);

    fem::app::AnnotationInput in = inputOf(a);
    in.result = &result;
    in.mode = 2;
    const fem::core::StaticResult* state = fem::setup::staticOf(result, 2);
    REQUIRE(state != nullptr);
    const fem::core::ResultFields fields = fem::core::fieldsOf(*state);
    const fem::core::ShapeSamples shape =
        fem::core::sampleShape(fields, {.perBeam = 5, .threads = 0, .frames = false});
    const fem::core::FieldSamples field = fem::core::sampleField(fields, shape, ResultQuantity::Mz);
    in.fields = &fields;
    in.shape = &shape;
    in.field = &field;
    in.display = fem::app::displayFor(in.settings, field, 25.0, false, nullptr, nullptr,
                                      std::pair{-70.0, 90.0});
    CHECK(in.display.min == -70.0);
    CHECK(in.display.max == 90.0);
    CHECK(in.display.animation == fem::render::Animation::Static);
    fem::render::ResultAnnotations out = fem::app::annotationsFor(in);
    REQUIRE(out.headline.size() == 3);
    CHECK(out.headline[2] ==
          QStringLiteral("Instant 3 of 3: t = %1 s").arg(fem::app::formatResult(0.5)));
    CHECK(legendOf(out).title.contains(unitOf(a, s::quantity::kMoment)));
    // The reactions of the instant.
    const auto reactions = labelsOf(out, fem::render::ResultLabel::Kind::Reaction);
    REQUIRE(reactions.size() == result.supported.size());
    const auto first = static_cast<std::size_t>(result.supported.front());
    CHECK(reactions[0].text.contains(fem::app::formatResult(state->reactions[first].y())));
    // The user's range wins.
    in.settings.rangeFixed = true;
    in.settings.rangeMin = 1.0;
    in.settings.rangeMax = 2.0;
    CHECK(fem::app::displayFor(in.settings, field, 25.0, false, nullptr, nullptr,
                               std::pair{-70.0, 90.0})
              .max == 2.0);

    std::get<fem::core::TransientResult>(result.data).groundMotion = true;
    out = fem::app::annotationsFor(in);
    REQUIRE(out.headline.size() == 4);
    CHECK(out.headline[3] == QStringLiteral("Displacements relative to the base"));
}
