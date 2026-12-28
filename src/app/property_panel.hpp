#pragma once

// Feature 010 (design §5.5, REQ-010-19): the properties of the item
// selected in the model tree, as a form made from its fields.

#include "fields.hpp"

#include <fem/core/mesh.hpp>
#include <fem/mesher/mesh_quality.hpp>
#include <fem/setup/document.hpp>

#include <QPointer>
#include <QWidget>

#include <array>
#include <optional>
#include <vector>

class QFormLayout;

namespace fem::app {

class ModelController;

class PropertyPanel : public QWidget
{
    Q_OBJECT

public:
    explicit PropertyPanel(ModelController* controller, QWidget* parent = nullptr);

    // The item to show; none for an empty panel.
    void showItem(std::optional<fem::setup::ItemId> id);
    // Feature 016 (REQ-016-26, 27): the drawing whose entities are shown,
    // changed through the undo stack of the controller; and the entities
    // selected in it, shown when no item is.
    void setDrawing(geom::Drawing* drawing);
    void showEntities(std::vector<fem::geom::EntityId> ids);

    // Feature 023 (REQ-023-15): the quality of the one mesh element selected,
    // read only, shown when no item and no entity is; nothing to hide it.
    struct ElementQualityView
    {
        core::ElementIndex element = -1;
        core::ExternalId id = 0; // as the user sees it
        QString type;            // "Tri3"
        mesher::ElementQuality quality;
        // Past the limit, in the order ScaledJacobian, AspectRatio, MinAngle,
        // MaxAngle.
        std::array<bool, mesher::kQualityMetricCount> poor{};
    };
    void showElementQuality(std::optional<ElementQualityView> view);
    [[nodiscard]] const std::optional<ElementQualityView>& elementQuality() const noexcept
    {
        return m_elementQuality;
    }

signals:
    // REQ-010-05: the outline of a solid polygon section from the closed
    // polylines selected in the drawing.
    // (A setup::ItemId as quint64, a type the moc handles everywhere.)
    void solidFromSelectionRequested(quint64 id);

private:
    void rebuild();
    void addField(QFormLayout* form, const Field& field, const setup::Item& item);
    // REQ-024-07: the 2D assignment of the regions shown, edited as its item.
    void addPlaneFields(QFormLayout* form);
    // REQ-035-03: the fields of the first assignment T (of 2D elements or of
    // shells) with one of the entities shown as a target.
    template <typename T>
    void addAssignmentFields(QFormLayout* form, const QString& title);
    // REQ-016-26: the fields of the entities shown.
    void addEntityFields(QFormLayout* form);
    void addEntityField(QFormLayout* form, const EntityField& field);
    // REQ-023-15
    void addElementQuality(QFormLayout* form);
    void pushEntityEdit(geom::DrawingEdit edit);
    // REQ-010-05, 06: what the core computes for a section, its drawing and
    // the editors of the thin-walled and polygon shapes.
    void addSection(QFormLayout* form, const setup::SectionItem& section);
    // A value typed or picked: written into a copy of the item and pushed,
    // or `editor` is marked invalid.
    void edit(const Field& field, const FieldValue& value, QWidget* editor);
    void editItem(setup::ItemId id, const Field& field, const FieldValue& value, QWidget* editor);

    ModelController* m_controller = nullptr;
    std::optional<setup::ItemId> m_item;
    geom::Drawing* m_drawing = nullptr;
    std::vector<geom::EntityId> m_entities;
    std::optional<ElementQualityView> m_elementQuality;
    QPointer<QWidget> m_body;
};

} // namespace fem::app
