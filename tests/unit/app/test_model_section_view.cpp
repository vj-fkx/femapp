// Feature 013 (design §5.7, §6): the extruded sections of the model, with
// the viewport replaced by a sink that records what it gets.

#include "frame_document.hpp"
#include "model_controller.hpp"
#include "model_section_view.hpp"
#include "test_application.hpp"

#include <fem/mesher/line_mesher.hpp>
#include <fem/render/mesh_scene.hpp>
#include <fem/setup/editing.hpp>

#include <QEventLoop>
#include <QTimer>
#include <QUndoStack>

#include <catch2/catch_test_macros.hpp>

#include <memory>
#include <utility>
#include <vector>

namespace {

namespace s = fem::setup;
namespace c = fem::core;
using fem::app::ModelSectionView;

struct Sink : fem::app::SectionSink
{
    int scenes = 0;
    std::shared_ptr<const fem::render::SectionScene> scene;
    bool plain = true;
    void setSectionScene(std::shared_ptr<const fem::render::SectionScene> s,
                         std::shared_ptr<const std::vector<float>> values) override
    {
        ++scenes;
        scene = std::move(s);
        plain = values == nullptr;
    }
};

// The frame of 010 in the controller, with or without its mesh.
struct Model
{
    fem::setup::test::Frame frame;
    fem::setup::test::Setup setup;
};

void fill(Model& m, fem::app::ModelController& controller, bool meshed)
{
    fem::setup::test::drawFrame(m.frame);
    fem::setup::test::prepare(m.setup, m.frame);
    s::DocumentEdit edit;
    for (const s::Item& item : m.setup.document.items()) {
        edit.added.push_back(item);
    }
    controller.push(std::move(edit), QStringLiteral("frame"));
    if (meshed) {
        auto mesh = fem::mesher::meshLines(m.frame.drawing);
        REQUIRE(mesh.has_value());
        controller.meshGenerated(
            fem::render::buildMeshScene(std::make_shared<const c::Mesh>(std::move(mesh->mesh))),
            std::make_shared<const fem::mesher::LineMeshMap>(std::move(mesh->map)),
            m.frame.drawing.revision());
    }
}

// Runs the event loop until the view says it is ready.
void waitReady(ModelSectionView& view)
{
    QEventLoop loop;
    bool done = false;
    QObject::connect(&view, &ModelSectionView::ready, &loop, [&] {
        done = true;
        loop.quit();
    });
    QTimer::singleShot(60000, &loop, &QEventLoop::quit);
    loop.exec();
    REQUIRE(done);
}

} // namespace

// REQ-013-07, 08, 10: the sections of the model follow its changes while
// shown, wait while a result is shown, and become lines past the budget.
TEST_CASE("the extruded sections of the model", "[app][section][view]")
{
    fem::app::test::application();
    Model m;
    QUndoStack undo;
    fem::app::ModelController controller(&undo, m.frame.drawing);
    fill(m, controller, true);
    Sink sink;
    ModelSectionView view(&controller, &sink);

    // Hidden: nothing is made.
    CHECK(view.builds() == 0);
    controller.push(s::setActiveCase(controller.document(), m.setup.loadCase),
                    QStringLiteral("active"));
    CHECK(view.builds() == 0);

    // Shown: the ten bars of the frame, extruded, plain.
    view.setShown(true);
    waitReady(view);
    CHECK(view.builds() == 1);
    CHECK(view.isAvailable());
    CHECK(view.detail() == fem::render::SectionDetail::Full);
    CHECK(sink.scenes == 1);
    REQUIRE(sink.scene);
    CHECK(sink.scene == view.scene());
    CHECK_FALSE(sink.scene->triangles().empty());
    CHECK(sink.plain);

    // Hidden and shown again, nothing changed: no job, the same scene.
    view.setShown(false);
    view.setShown(true);
    CHECK(view.builds() == 1);
    CHECK(sink.scenes == 2);
    CHECK(sink.scene == view.scene());

    // A change of the model: made again.
    const auto before = view.scene();
    undo.undo();
    waitReady(view);
    CHECK(view.builds() == 2);
    CHECK(sink.scenes == 3);
    CHECK(sink.scene != before);

    // While a result is shown, the result's sections stay in the viewport;
    // the model's come back when it goes.
    view.setResultShown(true);
    undo.redo();
    waitReady(view);
    CHECK(view.builds() == 3);
    CHECK(sink.scenes == 3);
    view.setResultShown(false);
    CHECK(sink.scenes == 4);
    CHECK(sink.scene == view.scene());

    // REQ-013-10: past the budget, the bars as lines.
    view.setBudget(1);
    undo.undo();
    waitReady(view);
    CHECK(view.detail() == fem::render::SectionDetail::Lines);
    REQUIRE(sink.scene);
    CHECK(sink.scene->triangles().empty());
}

// REQ-013-07 (design §7): without a mesh the model has no sections.
TEST_CASE("the sections of a model without a mesh", "[app][section][view]")
{
    fem::app::test::application();
    Model m;
    QUndoStack undo;
    fem::app::ModelController controller(&undo, m.frame.drawing);
    fill(m, controller, false);
    Sink sink;
    ModelSectionView view(&controller, &sink);
    view.setShown(true);
    waitReady(view);
    CHECK_FALSE(view.isAvailable());
    CHECK(sink.scenes == 1);
    CHECK_FALSE(sink.scene);
}
