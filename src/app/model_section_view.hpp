#pragma once

// Feature 013 (design §5.7, §6; REQ-013-07, 08, 10): the extruded sections
// of the model, without a result: built from the model as it is (its active
// case), sampled with their frames and extruded on a worker thread after
// each change of the model, while shown. While a result is shown the
// ResultView draws its own sections; this one gives the viewport back the
// model's when the result goes. It talks to the viewport through
// SectionSink, so that it is tested without a window.

#include <fem/render/section_scene.hpp>

#include <QObject>

#include <cstdint>
#include <memory>
#include <optional>
#include <vector>

namespace fem::app {

class ModelController;

class SectionSink
{
public:
    SectionSink() = default;
    virtual ~SectionSink() = default;
    SectionSink(const SectionSink&) = delete;
    SectionSink& operator=(const SectionSink&) = delete;
    SectionSink(SectionSink&&) = delete;
    SectionSink& operator=(SectionSink&&) = delete;

    // nullptr: no sections; the values: none (the model is plain).
    virtual void setSectionScene(std::shared_ptr<const render::SectionScene> scene,
                                 std::shared_ptr<const std::vector<float>> values) = 0;
};

// The work of the worker thread, without Qt: the sections of `model` on its
// own mesh; nullptr when the model has no mesh.
struct SectionSource;
[[nodiscard]] std::shared_ptr<const render::SectionScene>
prepareModelSections(const SectionSource& source,
                     std::size_t budget = render::kSectionTriangleBudget);

class ModelSectionView : public QObject
{
    Q_OBJECT

public:
    ModelSectionView(ModelController* controller, SectionSink* sink, QObject* parent = nullptr);

    // REQ-013-07: View > Show Sections, on the model.
    void setShown(bool shown);
    [[nodiscard]] bool isShown() const noexcept { return m_shown; }
    // While a result is shown its own sections are drawn: nothing is sent.
    void setResultShown(bool shown);

    // REQ-013-07 (design §7): false while the model has no sections to
    // draw (no mesh); known after the first job.
    [[nodiscard]] bool isAvailable() const noexcept { return m_scene != nullptr; }
    // REQ-013-10: Lines when even the simplified outlines did not fit.
    [[nodiscard]] render::SectionDetail detail() const noexcept;
    [[nodiscard]] const std::shared_ptr<const render::SectionScene>& scene() const noexcept
    {
        return m_scene;
    }

    // For the tests: the budget of the scene (REQ-013-10) and the jobs
    // started so far.
    void setBudget(std::size_t budget) { m_budget = budget; }
    [[nodiscard]] int builds() const noexcept { return m_builds; }

signals:
    // The sections of the last change are made (and with the viewport,
    // unless a result is shown).
    void ready();

private:
    void modelChanged();
    void request();
    void start();
    void finished(std::uint64_t id, std::shared_ptr<const render::SectionScene> scene);
    [[nodiscard]] bool upToDate() const noexcept
    {
        return m_builtId.has_value() && *m_builtId == m_requestId;
    }
    void send();

    ModelController* m_controller = nullptr;
    SectionSink* m_sink = nullptr;
    std::shared_ptr<const render::SectionScene> m_scene;
    std::size_t m_budget = render::kSectionTriangleBudget;
    std::uint64_t m_requestId = 0;          // bumped by every change of the model
    std::optional<std::uint64_t> m_builtId; // the request of m_scene
    int m_builds = 0;
    bool m_shown = false;
    bool m_resultShown = false;
    bool m_running = false;
    bool m_scheduled = false; // a job starts at the next turn of the event loop
};

} // namespace fem::app
