#include "property_panel.hpp"

#include "drawing_undo_command.hpp"
#include "field_editor.hpp"
#include "model_controller.hpp"
#include "model_dialogs.hpp"
#include "plane_text.hpp"
#include "quality_text.hpp"
#include "section_view.hpp"
#include "shell_text.hpp"
#include "thin_walled_table.hpp"

#include <fem/setup/editing.hpp>
#include <fem/setup/units.hpp>

#include <QColorDialog>
#include <QComboBox>
#include <QFormLayout>
#include <QLabel>
#include <QLineEdit>
#include <QPushButton>
#include <QTimer>
#include <QUndoStack>
#include <QVBoxLayout>

#include <algorithm>
#include <numbers>
#include <utility>

namespace fem::app {

PropertyPanel::PropertyPanel(ModelController* controller, QWidget* parent)
    : QWidget(parent)
    , m_controller(controller)
{
    // NOLINTNEXTLINE(cppcoreguidelines-owning-memory): owned by this widget.
    auto* layout = new QVBoxLayout(this);
    layout->setContentsMargins(4, 4, 4, 4);
    // The document changed (an edit, an undo): show the item as it is now.
    connect(controller, &ModelController::documentChanged, this, &PropertyPanel::rebuild);
    rebuild();
}

void PropertyPanel::showItem(std::optional<setup::ItemId> id)
{
    m_item = id;
    rebuild();
}

void PropertyPanel::setDrawing(geom::Drawing* drawing)
{
    m_drawing = drawing;
    // An undo or a redo may change the entities shown.
    connect(m_controller->undoStack(), &QUndoStack::indexChanged, this, [this] {
        if (!m_entities.empty()) {
            rebuild();
        }
    });
}

void PropertyPanel::showEntities(std::vector<geom::EntityId> ids)
{
    m_entities = std::move(ids);
    rebuild();
}

void PropertyPanel::showElementQuality(std::optional<ElementQualityView> view)
{
    m_elementQuality = std::move(view);
    rebuild();
}

void PropertyPanel::addElementQuality(QFormLayout* form)
{
    // NOLINTBEGIN(cppcoreguidelines-owning-memory): owned by the form.
    const ElementQualityView& view = *m_elementQuality;
    form->addRow(tr("Element:"), new QLabel(QString::number(view.id), m_body));
    form->addRow(tr("Type:"), new QLabel(view.type, m_body));
    constexpr std::array kMetrics = {
        mesher::QualityMetric::ScaledJacobian, mesher::QualityMetric::AspectRatio,
        mesher::QualityMetric::MinAngle, mesher::QualityMetric::MaxAngle};
    for (std::size_t k = 0; k < kMetrics.size(); ++k) {
        const mesher::QualityMetric metric = kMetrics.at(k);
        QString text = qualityValueText(metric, view.quality.value(metric));
        if (view.poor.at(k)) {
            text += qualityPoorSuffix();
        }
        auto* value = new QLabel(text, m_body);
        value->setObjectName(QStringLiteral("quality%1").arg(k));
        value->setTextInteractionFlags(Qt::TextSelectableByMouse);
        form->addRow(qualityMetricName(metric) + QStringLiteral(":"), value);
    }
    // NOLINTEND(cppcoreguidelines-owning-memory)
}

void PropertyPanel::rebuild()
{
    // The editor that finished the edit may be the sender: delete later.
    if (m_body) {
        m_body->deleteLater();
    }
    // NOLINTBEGIN(cppcoreguidelines-owning-memory): owned by their Qt parents.
    m_body = new QWidget(this);
    auto* form = new QFormLayout(m_body);
    // NOLINTEND(cppcoreguidelines-owning-memory)
    form->setContentsMargins(0, 0, 0, 0);
    layout()->addWidget(m_body);
    const setup::Item* item = m_item ? m_controller->document().find(*m_item) : nullptr;
    if (item == nullptr && m_drawing != nullptr && !m_entities.empty() &&
        !entityFieldsOf(*m_drawing, m_entities).empty()) {
        addEntityFields(form);
        addPlaneFields(form);
        return;
    }
    if (item == nullptr && m_elementQuality) {
        addElementQuality(form);
        return;
    }
    if (item == nullptr) {
        // NOLINTNEXTLINE(cppcoreguidelines-owning-memory): owned by the form.
        form->addRow(new QLabel(tr("Select an item of the model tree."), m_body));
        return;
    }
    // REQ-035-05: a spring on regions or surfaces is one per area.
    const auto* spring = std::get_if<setup::SpringItem>(item);
    const bool perArea = spring != nullptr && springOnFaces(*spring, m_controller->drawing());
    for (const Field& field : fieldsOf(*item, m_controller->document(), perArea)) {
        addField(form, field, *item);
    }
    if (const auto* section = std::get_if<setup::SectionItem>(item)) {
        addSection(form, *section);
    }
    // REQ-034-14: the function of time of a load case, in its dialog.
    if (std::holds_alternative<setup::LoadCase>(*item)) {
        // NOLINTNEXTLINE(cppcoreguidelines-owning-memory): owned by the body.
        auto* function = new QPushButton(tr("Function of Time..."), m_body);
        connect(function, &QPushButton::clicked, this,
                [this, id = setup::idOf(*item)] { editTimeFunction(this, m_controller, id); });
        form->addRow(function);
    }
}

void PropertyPanel::addSection(QFormLayout* form, const setup::SectionItem& section)
{
    // NOLINTBEGIN(cppcoreguidelines-owning-memory): the widgets are owned by
    // the body of the panel.
    const setup::UnitSystem units = m_controller->document().units();
    const setup::ItemId id = section.id;
    const auto* shape = section.data.shape ? &*section.data.shape : nullptr;

    // The editors of the shapes that have no fields.
    if (const auto* thin = shape != nullptr ? std::get_if<core::ThinWalled>(shape) : nullptr) {
        auto* table = new ThinWalledTable(
            *thin, QString::fromStdString(setup::unitLabel(units, setup::quantity::kLength)),
            m_body);
        connect(table, &ThinWalledTable::edited, this, [this, id](const core::ThinWalled& edited) {
            const setup::Item* current = m_controller->document().find(id);
            const auto* s = current != nullptr ? std::get_if<setup::SectionItem>(current) : nullptr;
            if (s == nullptr) {
                return;
            }
            setup::SectionItem changed = *s;
            changed.data.shape = edited;
            m_controller->push(setup::changeItem(m_controller->document(), changed),
                               tr("edit walls"));
        });
        form->addRow(table);
    } else if (shape != nullptr && std::holds_alternative<core::SolidPolygon>(*shape)) {
        auto* from = new QPushButton(tr("Outline from selected polylines"), m_body);
        from->setToolTip(tr("The largest closed polyline selected in the drawing is the "
                            "outline, the others are holes. The drawing x and y are the y and z "
                            "of the section."));
        connect(from, &QPushButton::clicked, this,
                [this, id] { emit solidFromSelectionRequested(static_cast<quint64>(id)); });
        form->addRow(from);
    }

    // REQ-010-06: the properties of the core, or its message.
    auto* heading = new QLabel(tr("Computed properties"), m_body);
    QFont bold = heading->font();
    bold.setBold(true);
    heading->setFont(bold);
    form->addRow(heading);
    const auto solved = core::solveSection(section.data);
    if (!solved) {
        auto* problem = new QLabel(QString::fromStdString(solved.error().message), m_body);
        problem->setWordWrap(true);
        problem->setStyleSheet(QStringLiteral("color: #d04040;"));
        form->addRow(problem);
        if (shape != nullptr) {
            auto* view = new SectionView(m_body);
            view->setSection(*shape, nullptr);
            form->addRow(view);
        }
        return;
    }
    const core::SectionProperties& p = (*solved)->properties();
    const auto row = [&](const QString& label, const QString& value, setup::Quantity quantity) {
        const QString unit = QString::fromStdString(setup::unitLabel(units, quantity));
        auto* text = new QLabel(unit.isEmpty() ? value : value + QLatin1Char(' ') + unit, m_body);
        text->setTextInteractionFlags(Qt::TextSelectableByMouse);
        form->addRow(label, text);
    };
    const auto number = [](double v) { return QString::number(v, 'g', 6); };
    const auto pair = [&](const Eigen::Vector2d& v) {
        return QStringLiteral("(%1, %2)").arg(number(v.x()), number(v.y()));
    };
    namespace q = setup::quantity;
    row(tr("A"), number(p.area), q::kArea);
    row(tr("Centroid (y, z)"), pair(p.centroid), q::kLength);
    row(tr("Principal angle"),
        QStringLiteral("%1°").arg(number(p.principalAngle * 180.0 / std::numbers::pi)), {});
    row(tr("Iy'"), number(p.inertiaY), q::kInertia);
    row(tr("Iz'"), number(p.inertiaZ), q::kInertia);
    row(tr("J"), number(p.torsionConstant), q::kInertia);
    row(tr("Iw"), number(p.warpingConstant), q::kWarping);
    row(tr("Shear centre (y', z')"), pair(p.shearCentre), q::kLength);
    const auto optionalArea = [&](const QString& label, const std::optional<double>& v) {
        if (v) {
            row(label, number(*v), q::kArea);
        } else {
            form->addRow(label, new QLabel(tr("(not computed)"), m_body));
        }
    };
    optionalArea(tr("Asy'"), p.shearAreaY);
    optionalArea(tr("Asz'"), p.shearAreaZ);
    row(tr("βy'"), number(p.monosymmetryY), q::kLength);
    row(tr("βz'"), number(p.monosymmetryZ), q::kLength);
    row(tr("r0²"), number(p.polarRadius2), q::kArea);
    if (shape != nullptr) {
        auto* view = new SectionView(m_body);
        view->setSection(*shape, solved->get());
        form->addRow(view);
    }
    // NOLINTEND(cppcoreguidelines-owning-memory)
}

void PropertyPanel::addField(QFormLayout* form, const Field& field, const setup::Item& item)
{
    const QString unit =
        QString::fromStdString(setup::unitLabel(m_controller->document().units(), field.quantity));
    addFieldEditor(form, m_body, field, field.get(item), unit,
                   [this](const Field& f, const FieldValue& value, QWidget* editor) {
                       edit(f, value, editor);
                   });
}

void PropertyPanel::addPlaneFields(QFormLayout* form)
{
    addAssignmentFields<setup::PlaneAssignmentItem>(form, planeAssignmentText());
    addAssignmentFields<setup::ShellAssignmentItem>(form, shellAssignmentText());
}

template <typename T>
void PropertyPanel::addAssignmentFields(QFormLayout* form, const QString& title)
{
    // The assignment that has one of the entities shown as a target; the
    // first one.
    const T* plane = nullptr;
    for (const setup::Item& item : m_controller->document().items()) {
        const auto* p = std::get_if<T>(&item);
        if (p != nullptr && std::ranges::any_of(m_entities, [p](geom::EntityId id) {
                return std::ranges::find(p->targets.entities, id) != p->targets.entities.end();
            })) {
            plane = p;
            break;
        }
    }
    if (plane == nullptr) {
        return;
    }
    // NOLINTBEGIN(cppcoreguidelines-owning-memory): owned by the body.
    auto* heading = new QLabel(title, m_body);
    QFont bold = heading->font();
    bold.setBold(true);
    heading->setFont(bold);
    form->addRow(heading);
    // NOLINTEND(cppcoreguidelines-owning-memory)
    const setup::ItemId id = plane->id;
    const setup::Item item = *plane;
    const setup::UnitSystem units = m_controller->document().units();
    for (const Field& field : fieldsOf(item, m_controller->document())) {
        addFieldEditor(form, m_body, field, field.get(item),
                       QString::fromStdString(setup::unitLabel(units, field.quantity)),
                       [this, id](const Field& f, const FieldValue& value, QWidget* editor) {
                           editItem(id, f, value, editor);
                       });
    }
}

void PropertyPanel::edit(const Field& field, const FieldValue& value, QWidget* editor)
{
    if (m_item) {
        editItem(*m_item, field, value, editor);
    }
}

void PropertyPanel::editItem(setup::ItemId id, const Field& field, const FieldValue& value,
                             QWidget* editor)
{
    if (!field.set) {
        return;
    }
    const setup::Item* current = m_controller->document().find(id);
    if (current == nullptr) {
        return;
    }
    // The same value again (the focus left a field): no edit to undo.
    if (field.get(*current) == value) {
        markInvalid(editor, false);
        return;
    }
    setup::Item changed = *current;
    // REQ-010-19: an invalid value stays in its field, marked, and nothing
    // goes to the document.
    if (!field.set(changed, value)) {
        markInvalid(editor, true);
        return;
    }
    m_controller->push(setup::changeItem(m_controller->document(), changed),
                       tr("edit %1").arg(field.label));
}

void PropertyPanel::addEntityFields(QFormLayout* form)
{
    for (const EntityField& field : entityFieldsOf(*m_drawing, m_entities)) {
        addEntityField(form, field);
    }
}

void PropertyPanel::addEntityField(QFormLayout* form, const EntityField& field)
{
    // NOLINTBEGIN(cppcoreguidelines-owning-memory): owned by the body.
    if (field.role == EntityFieldRole::Type || field.role == EntityFieldRole::Data) {
        QString text = field.text;
        const QString unit = QString::fromStdString(
            setup::unitLabel(m_controller->document().units(), field.quantity));
        if (!text.isEmpty() && !unit.isEmpty()) {
            text += QLatin1Char(' ') + unit;
        }
        auto* label = new QLabel(text, m_body);
        label->setTextInteractionFlags(Qt::TextSelectableByMouse);
        form->addRow(field.label, label);
        return;
    }
    // REQ-018-17: the text of dimensions, "<>" for the measure; empty
    // when they differ.
    if (field.role == EntityFieldRole::DimText) {
        auto* line = new QLineEdit(field.text, m_body);
        line->setPlaceholderText(tr("<> (the measure)"));
        connect(line, &QLineEdit::editingFinished, this, [this, line] {
            if (m_drawing != nullptr) {
                pushEntityEdit(dimTextEdit(*m_drawing, m_entities, line->text()));
            }
        });
        form->addRow(field.label, line);
        return;
    }
    // REQ-021-21: the mesh divisions of regions, "Auto" or "n1 x n2"; empty
    // when they differ; an invalid entry is refused and the field restored.
    if (field.role == EntityFieldRole::MeshDivisions) {
        auto* line = new QLineEdit(field.text, m_body);
        line->setPlaceholderText(tr("Auto or n1 x n2"));
        // NOLINTNEXTLINE(bugprone-exception-escape): only allocation failures can escape.
        connect(line, &QLineEdit::editingFinished, this, [this, line] {
            if (m_drawing == nullptr) {
                return;
            }
            if (auto edit = regionDivisionsEdit(*m_drawing, m_entities, line->text())) {
                pushEntityEdit(std::move(*edit));
            } else {
                QTimer::singleShot(0, this, &PropertyPanel::rebuild);
            }
        });
        form->addRow(field.label, line);
        return;
    }
    // REQ-022-16: the mesh size of regions, "Auto" or a length.
    if (field.role == EntityFieldRole::MeshSize) {
        auto* line = new QLineEdit(field.text, m_body);
        line->setPlaceholderText(tr("Auto or a length"));
        // NOLINTNEXTLINE(bugprone-exception-escape): only allocation failures can escape.
        connect(line, &QLineEdit::editingFinished, this, [this, line] {
            if (m_drawing == nullptr) {
                return;
            }
            if (auto edit = regionSizeEdit(*m_drawing, m_entities, line->text())) {
                pushEntityEdit(std::move(*edit));
            } else {
                QTimer::singleShot(0, this, &PropertyPanel::rebuild);
            }
        });
        form->addRow(field.label, line);
        return;
    }
    // REQ-026-18: a typed option of a solid or of a sweep; an entry refused
    // is restored, as above.
    if (field.role == EntityFieldRole::MeshOption && field.type) {
        auto* line = new QLineEdit(field.text, m_body);
        line->setPlaceholderText(field.hint);
        // NOLINTNEXTLINE(bugprone-exception-escape): only allocation failures can escape.
        connect(line, &QLineEdit::editingFinished, this, [this, line, field] {
            if (m_drawing == nullptr) {
                return;
            }
            if (auto edit = meshOptionTextEdit(*m_drawing, m_entities, field, line->text())) {
                pushEntityEdit(std::move(*edit));
            } else {
                QTimer::singleShot(0, this, &PropertyPanel::rebuild);
            }
        });
        form->addRow(field.label, line);
        return;
    }
    auto* combo = new QComboBox(m_body);
    combo->addItems(field.choices);
    // -1 (blank) when the entities differ.
    combo->setCurrentIndex(field.current);
    // NOLINTEND(cppcoreguidelines-owning-memory)
    // NOLINTNEXTLINE(bugprone-exception-escape): only allocation failures can escape.
    connect(combo, &QComboBox::activated, this, [this, field](int index) {
        if (m_drawing == nullptr) {
            return;
        }
        if (field.role == EntityFieldRole::Color && index == field.otherIndex) {
            const QColor chosen = QColorDialog::getColor(Qt::white, this, tr("Entity Color"));
            if (!chosen.isValid()) {
                rebuild();
                return;
            }
            const QColor rgb = chosen.toRgb();
            pushEntityEdit(
                geom::assignColor(*m_drawing, m_entities,
                                  geom::Color{.r = static_cast<std::uint8_t>(rgb.red()),
                                              .g = static_cast<std::uint8_t>(rgb.green()),
                                              .b = static_cast<std::uint8_t>(rgb.blue())}));
            return;
        }
        if (auto edit = entityChoiceEdit(*m_drawing, m_entities, field, index)) {
            pushEntityEdit(std::move(*edit));
        } else {
            // REQ-026-17: a sweep mode that a solid does not allow.
            QTimer::singleShot(0, this, &PropertyPanel::rebuild);
        }
    });
    form->addRow(field.label, combo);
}

void PropertyPanel::pushEntityEdit(geom::DrawingEdit edit)
{
    if (edit.empty()) {
        return;
    }
    // REQ-016-27: one step of the shared stack, applied by the push.
    // NOLINTBEGIN(cppcoreguidelines-owning-memory): the stack takes it.
    m_controller->undoStack()->push(
        new DrawingUndoCommand(*m_drawing, std::move(edit), tr("edit properties"), false));
    // NOLINTEND(cppcoreguidelines-owning-memory)
}

} // namespace fem::app
