#include "model_section_view.hpp"

#include "model_controller.hpp"
#include "result_view.hpp"
#include "section_outlines.hpp"

#include <fem/core/bar_geometry.hpp>
#include <fem/core/result_sampling.hpp>
#include <fem/setup/build.hpp>

#include <QThread>
#include <QTimer>
#include <QUndoStack>

#include <utility>

namespace fem::app {

std::shared_ptr<const render::SectionScene> prepareModelSections(const SectionSource& source,
                                                                 std::size_t budget)
{
    // The loads do not matter here: the active case, or none.
    const setup::LoadSelection load{.item = source.document.activeCase().value_or(setup::ItemId{})};
    const setup::BuildResult built =
        setup::buildModel(source.document, source.drawing, source.mesh, load);
    const auto geometry = core::geometryOf(built.model);
    if (!geometry) {
        return nullptr; // REQ-013-07 (design §7): no mesh, no sections
    }
    const core::ShapeSamples shape =
        core::sampleShape(geometry->fields(), {.perBeam = 0, .threads = 0, .frames = true});
    const std::vector<render::SectionOutline> outlines =
        barOutlines(built.model.sections, geometry->sections, shape);
    return render::buildSectionScene(shape, outlines, budget);
}

ModelSectionView::ModelSectionView(ModelController* controller, SectionSink* sink, QObject* parent)
    : QObject(parent)
    , m_controller(controller)
    , m_sink(sink)
{
    connect(controller, &ModelController::documentChanged, this, &ModelSectionView::modelChanged);
    connect(controller, &ModelController::meshChanged, this, &ModelSectionView::modelChanged);
    connect(controller->undoStack(), &QUndoStack::indexChanged, this,
            &ModelSectionView::modelChanged);
}

render::SectionDetail ModelSectionView::detail() const noexcept
{
    return m_scene ? m_scene->detail() : render::SectionDetail::Full;
}

void ModelSectionView::setShown(bool shown)
{
    if (shown == m_shown) {
        return;
    }
    m_shown = shown;
    if (!shown) {
        return; // the viewport hides them; the scene is kept
    }
    if (upToDate()) {
        send(); // nothing changed meanwhile
    } else {
        request();
    }
}

void ModelSectionView::setResultShown(bool shown)
{
    if (shown == m_resultShown) {
        return;
    }
    m_resultShown = shown;
    if (!shown && m_shown) {
        send(); // the model's sections again
    }
}

void ModelSectionView::modelChanged()
{
    ++m_requestId; // what was made is out of date
    if (m_shown) {
        request();
    }
}

void ModelSectionView::request()
{
    // One job for the signals of one change (the document, the undo stack);
    // while one runs, it starts again when it ends, if out of date.
    if (m_running || m_scheduled) {
        return;
    }
    m_scheduled = true;
    QTimer::singleShot(0, this, [this] {
        m_scheduled = false;
        if (m_shown && !m_running && !upToDate()) {
            start();
        }
    });
}

void ModelSectionView::start()
{
    ++m_builds;
    const std::uint64_t id = m_requestId;
    // A copy of the model as it is now (it changes here meanwhile).
    auto source = std::make_shared<SectionSource>();
    source->document = m_controller->document();
    source->drawing = m_controller->drawing();
    source->mesh = m_controller->mesh();
    const std::size_t budget = m_budget;
    auto out = std::make_shared<std::shared_ptr<const render::SectionScene>>();
    QThread* thread =
        QThread::create([out, source, budget] { *out = prepareModelSections(*source, budget); });
    m_running = true;
    // Queued: QThread::finished is emitted on the worker thread.
    connect(
        thread, &QThread::finished, this, [this, id, out] { finished(id, *out); },
        Qt::QueuedConnection);
    connect(thread, &QThread::finished, thread, &QObject::deleteLater);
    thread->start();
}

void ModelSectionView::finished(std::uint64_t id, std::shared_ptr<const render::SectionScene> scene)
{
    m_running = false;
    if (id == m_requestId) {
        m_scene = std::move(scene);
        m_builtId = id;
        if (m_shown) {
            send();
        }
        emit ready();
    }
    // Out of date meanwhile: again, with the model as it is now.
    if (m_shown && !upToDate()) {
        request();
    }
}

void ModelSectionView::send()
{
    if (!m_resultShown) {
        m_sink->setSectionScene(m_scene, nullptr);
    }
}

} // namespace fem::app
