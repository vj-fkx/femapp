// Feature 033 (REQ-033-09): the nodal masses in the window (T03), on the
// offscreen platform: the command of the Model menu with its dialog, the row
// of the tree, the properties, the symbol, undo and delete, and the texts.

#include "drafting_controller.hpp"
#include "frame_document.hpp"
#include "main_window.hpp"
#include "model_controller.hpp"
#include "model_tree.hpp"
#include "property_panel.hpp"
#include "widgets_application.hpp"

#include <fem/geom/drawing.hpp>
#include <fem/render/symbols.hpp>
#include <fem/render/viewport.hpp>
#include <fem/setup/document.hpp>
#include <fem/setup/editing.hpp>

#include <QAction>
#include <QApplication>
#include <QDialog>
#include <QFile>
#include <QFormLayout>
#include <QLabel>
#include <QLineEdit>
#include <QMenu>
#include <QModelIndex>
#include <QString>
#include <QTimer>
#include <QUndoStack>

#include <catch2/catch_test_macros.hpp>

#include <functional>
#include <memory>
#include <optional>
#include <variant>
#include <vector>

namespace {

namespace s = fem::setup;
namespace geom = fem::geom;
using fem::app::DraftingController;
using fem::app::MainWindow;
using fem::app::ModelController;
using fem::app::ModelTree;
using geom::Vec3;

// The line edit of the field labelled `label` in the forms of `widget`.
QLineEdit* editorOf(const QWidget& widget, const QString& label)
{
    for (const QLabel* l : widget.findChildren<QLabel*>()) {
        auto* form = l->text() == label && l->parentWidget() != nullptr
                         ? qobject_cast<QFormLayout*>(l->parentWidget()->layout())
                         : nullptr;
        if (form == nullptr) {
            continue;
        }
        for (int row = 0; row < form->rowCount(); ++row) {
            const QLayoutItem* name = form->itemAt(row, QFormLayout::LabelRole);
            QLayoutItem* field = form->itemAt(row, QFormLayout::FieldRole);
            if (name == nullptr || name->widget() != l || field == nullptr) {
                continue;
            }
            if (auto* line = qobject_cast<QLineEdit*>(field->widget())) {
                return line;
            }
            if (field->widget() != nullptr) {
                return field->widget()->findChild<QLineEdit*>();
            }
            for (int k = 0; field->layout() != nullptr && k < field->layout()->count(); ++k) {
                if (auto* line = qobject_cast<QLineEdit*>(field->layout()->itemAt(k)->widget())) {
                    return line;
                }
            }
        }
    }
    return nullptr;
}

void type(QLineEdit* line, const QString& text)
{
    REQUIRE(line != nullptr);
    line->setText(text);
    emit line->textEdited(text);
    emit line->editingFinished();
}

// Runs `act` on the next modal dialog, then accepts it.
void onNextDialog(const std::function<void(QDialog&)>& act)
{
    auto attempt = std::make_shared<std::function<void()>>();
    *attempt = [attempt, act] {
        if (auto* dialog = qobject_cast<QDialog*>(QApplication::activeModalWidget())) {
            act(*dialog);
            dialog->accept();
            return;
        }
        QTimer::singleShot(10, *attempt);
    };
    QTimer::singleShot(0, *attempt);
}

QAction* massAction(const MainWindow& window)
{
    for (QAction* action : window.findChildren<QAction*>()) {
        if (action->text() == QStringLiteral("&Nodal Mass...")) {
            return action;
        }
    }
    return nullptr;
}

std::vector<s::NodalMassItem> massesOf(const ModelController& model)
{
    std::vector<s::NodalMassItem> found;
    for (const s::Item& item : model.document().items()) {
        if (const auto* mass = std::get_if<s::NodalMassItem>(&item)) {
            found.push_back(*mass);
        }
    }
    return found;
}

} // namespace

TEST_CASE("REQ-033-09: a nodal mass from the menu, in the tree and undone", "[app][nodal_mass]")
{
    fem::app::test::ensureWidgetsApplication();
    qputenv("FEM_RHI_BACKEND", "null");
    MainWindow window;
    window.setQuietMessages(true);
    auto* drafting = window.findChild<DraftingController*>();
    auto* model = window.findChild<ModelController*>();
    auto* viewport = window.findChild<fem::render::Viewport*>();
    auto* panel = window.findChild<fem::app::PropertyPanel*>();
    REQUIRE((drafting != nullptr && model != nullptr && viewport != nullptr && panel != nullptr));
    geom::Drawing drawing;
    const geom::EntityId point = fem::setup::test::addPoint(drawing, Vec3(1, 2, 0));
    drafting->restore(drawing, false);

    QAction* action = massAction(window);
    REQUIRE(action != nullptr);
    viewport->setDrawingSelection({point});
    onNextDialog([](QDialog& dialog) {
        CHECK(dialog.windowTitle() == QStringLiteral("Nodal mass"));
        type(editorOf(dialog, QStringLiteral("Mass")), QStringLiteral("2.5"));
        type(editorOf(dialog, QStringLiteral("Inertia about z")), QStringLiteral("0.5"));
    });
    action->trigger();
    auto masses = massesOf(*model);
    REQUIRE(masses.size() == 1);
    CHECK(masses.front().targets.entities == std::vector{point});
    CHECK(masses.front().data.mass == 2.5);
    CHECK(masses.front().data.inertia == Eigen::Vector3d(0.0, 0.0, 0.5));

    // The tree and the symbol of the viewport.
    const ModelTree tree(model);
    const s::ItemId id = masses.front().id;
    const QModelIndex row = tree.indexOf(id);
    REQUIRE(row.isValid());
    CHECK(tree.groupAt(row) == ModelTree::Group::Masses);
    CHECK(row.parent().data().toString() == QStringLiteral("Nodal masses"));
    CHECK(row.data().toString() == QStringLiteral("Nodal mass 2.5 t (1 target(s))"));
    QApplication::processEvents();
    REQUIRE(model->symbols() != nullptr);
    CHECK(model->symbols()->masses == std::vector<Vec3>{Vec3(1, 2, 0)});

    // Undone, done again, and deleted.
    model->undoStack()->undo();
    CHECK(massesOf(*model).empty());
    model->undoStack()->redo();
    REQUIRE(massesOf(*model).size() == 1);
    REQUIRE(model->push(s::removeItem(model->document(), id), QStringLiteral("delete")));
    CHECK(massesOf(*model).empty());
    model->undoStack()->undo();
    CHECK(massesOf(*model).size() == 1);
}

TEST_CASE("REQ-033-09: a nodal mass changed in the properties", "[app][nodal_mass]")
{
    fem::app::test::ensureWidgetsApplication();
    const geom::Drawing drawing;
    QUndoStack undo;
    ModelController model(&undo, drawing);
    s::NodalMassItem item{.id = {}, .targets = {}, .data = {.nodes = {}, .mass = 1.0}};
    item.targets.groups = {{.name = "tip", .dimension = 0}};
    const auto id = model.add(item, QStringLiteral("mass"));
    REQUIRE(id.has_value());
    fem::app::PropertyPanel panel(&model);
    panel.showItem(id);
    type(editorOf(panel, QStringLiteral("Mass")), QStringLiteral("4"));
    REQUIRE(massesOf(model).size() == 1);
    CHECK(massesOf(model).front().data.mass == 4.0);
    CHECK(massesOf(model).front().targets.groups == item.targets.groups);
}

TEST_CASE("REQ-033-15: the texts of the nodal masses are translated", "[app][nodal_mass][i18n]")
{
    QFile file(QStringLiteral(FEMAPP_SOURCE_DIR "/src/app/i18n/femapp_pt_BR.ts"));
    REQUIRE(file.open(QIODevice::ReadOnly));
    const QString ts = QString::fromUtf8(file.readAll());
    for (const char* source : {"&amp;Nodal Mass...", "Nodal mass", "assign nodal masses",
                               "Nodal masses", "Nodal mass %1 %2 (%3)", "Mass", "Inertia about x",
                               "Inertia about y", "Inertia about z"}) {
        INFO(source);
        CHECK(ts.contains(QStringLiteral("<source>") + QString::fromUtf8(source) +
                          QStringLiteral("</source>\n        <translation>")));
    }
}
