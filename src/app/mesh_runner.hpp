#pragma once

#include <fem/geom/drawing.hpp>
#include <fem/mesher/drawing_mesher.hpp>
#include <fem/mesher/mesh_progress.hpp>
#include <fem/mesher/mesh_quality.hpp>
#include <fem/render/mesh_scene.hpp>

#include <QObject>

#include <atomic>
#include <cstdint>
#include <memory>
#include <stop_token>

namespace fem::app {

// REQ-009-13; REQ-023-18: meshes a copy of the drawing, computes the quality
// of the mesh and builds its scene, all on one worker thread, so that the
// interface stays responsive. Results come back on the thread of this object.
// Was LineMeshJob (009 to 022).
class MeshRunner : public QObject
{
    Q_OBJECT

public:
    // REQ-023-19: where a run is. `fraction` (0..1) only grows during a run:
    // meshDrawing 0 to 0.80, the quality 0.80 to 0.95, the scene 0.95 to 1.
    struct Progress
    {
        mesher::MeshStage stage = mesher::MeshStage::Bars;
        int done = 0;  // regions or solids done (MeshStage::Regions, Solids), else 0
        int total = 0; // regions or solids in all, else 0
        double fraction = 0.0;
    };

    explicit MeshRunner(QObject* parent = nullptr);
    ~MeshRunner() override;
    MeshRunner(const MeshRunner&) = delete;
    MeshRunner& operator=(const MeshRunner&) = delete;
    MeshRunner(MeshRunner&&) = delete;
    MeshRunner& operator=(MeshRunner&&) = delete;

    [[nodiscard]] bool isRunning() const noexcept { return m_running; }

    // Copies the drawing and its revision; ignored (returns false) while
    // another run is going. REQ-021-18, 19: the regions and the bars, by
    // mesher::meshDrawing.
    bool start(const geom::Drawing& drawing, const mesher::DrawingMeshOptions& options);
    // REQ-G-05, REQ-023-20: stops the running job at its next check; it ends
    // with failed(Cancelled) and nothing else.
    void cancel();

    // REQ-023-19: read from any thread; the last run's state when idle.
    [[nodiscard]] Progress progress() const;

signals:
    void started();
    // `revision` is the revision of the drawing that was meshed; `map` ties
    // the mesh to the drawing (feature 010, design §5.8; 021: the regions'
    // elements and nodes too); `quality` is that of every element (023).
    void finished(std::shared_ptr<const fem::render::MeshScene> scene,
                  const fem::mesher::DrawingMeshReport& report,
                  std::shared_ptr<const fem::mesher::LineMeshMap> map,
                  std::shared_ptr<const fem::mesher::MeshQuality> quality, std::uint64_t revision);
    void failed(const fem::mesher::DrawingMeshError& error);

private:
    // Shared with the worker thread, which may outlive this object.
    struct Shared
    {
        std::atomic<int> stage{0};
        std::atomic<int> done{0};
        std::atomic<int> total{0};
        std::atomic<double> fraction{0.0};

        // Raises the fraction to `value` if it is higher (REQ-023-19).
        void raise(double value) noexcept;
    };

    bool m_running = false;
    std::stop_source m_stop;
    std::shared_ptr<Shared> m_shared;
};

} // namespace fem::app
