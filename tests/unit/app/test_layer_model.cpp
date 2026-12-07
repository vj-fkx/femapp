#include "layer_model.hpp"
#include "test_application.hpp"

#include <fem/geom/drawing.hpp>

#include <QColor>
#include <QString>
#include <QStringList>
#include <QUndoStack>

#include <catch2/catch_test_macros.hpp>

// Feature 016, T35 (design §5.10; REQ-016-24, 27, 38): the layer panel's
// model over a drawing: the rows, the edits through geom, the refusals and
// one undo step for each change.

namespace {

using fem::app::LayerModel;
using fem::geom::Color;
using fem::geom::Drawing;
using fem::geom::DrawingEdit;
using fem::geom::Entity;
using fem::geom::LayerId;
using fem::geom::LayerProblem;
using fem::geom::LayerRefusal;
using fem::geom::LineEntity;
using fem::geom::Vec3;

struct Fixture
{
    Fixture() { static_cast<void>(fem::app::test::application()); }

    Drawing drawing;
    QUndoStack undo;
    LayerModel model{drawing, &undo};
};

QVariant cell(const LayerModel& model, int row, int column, int role = Qt::DisplayRole)
{
    return model.data(model.index(row, column), role);
}

bool checked(const LayerModel& model, int row, int column)
{
    return cell(model, row, column, Qt::CheckStateRole).toInt() == Qt::Checked;
}

void addLine(Drawing& drawing, LayerId layer)
{
    drawing.apply(DrawingEdit{
        .removed = {},
        .added = {Entity{.id = drawing.nextId(),
                         .shape = LineEntity{.start = Vec3::Zero(), .end = Vec3::UnitX()},
                         .layer = layer}}});
}

} // namespace

TEST_CASE("the layer model shows the layers of the drawing", "[app][layers]")
{
    const Fixture f;
    REQUIRE(f.model.rowCount() == 1);
    CHECK(f.model.columnCount() == LayerModel::ColumnCount);
    CHECK(cell(f.model, 0, LayerModel::Name).toString() == QStringLiteral("0"));
    CHECK(checked(f.model, 0, LayerModel::Current));
    CHECK(checked(f.model, 0, LayerModel::Visible));
    CHECK_FALSE(checked(f.model, 0, LayerModel::Locked));
    CHECK(cell(f.model, 0, LayerModel::ColorColumn, Qt::EditRole).value<QColor>() ==
          QColor(255, 255, 255));
    CHECK(f.model.headerData(LayerModel::Name, Qt::Horizontal, Qt::DisplayRole).toString() ==
          QStringLiteral("Name"));
    // The layer "0" keeps its name.
    CHECK_FALSE(f.model.flags(f.model.index(0, LayerModel::Name)).testFlag(Qt::ItemIsEditable));
}

TEST_CASE("each change of the layer model is one undo step", "[app][layers]")
{
    Fixture f;

    REQUIRE(f.model.addLayer());
    REQUIRE(f.model.rowCount() == 2);
    CHECK(cell(f.model, 1, LayerModel::Name).toString() == QStringLiteral("Layer1"));
    CHECK(f.undo.count() == 1);
    REQUIRE(f.model.addLayer());
    CHECK(cell(f.model, 2, LayerModel::Name).toString() == QStringLiteral("Layer2"));

    CHECK(
        f.model.setData(f.model.index(1, LayerModel::Name), QStringLiteral("Beams"), Qt::EditRole));
    CHECK(f.drawing.findLayer("beams") != nullptr);
    CHECK(f.model.setColor(1, QColor(255, 0, 0)));
    CHECK(f.drawing.findLayer(f.model.layerAt(1))->color == Color{.r = 255, .g = 0, .b = 0});
    CHECK(
        f.model.setData(f.model.index(1, LayerModel::Visible), Qt::Unchecked, Qt::CheckStateRole));
    CHECK_FALSE(f.drawing.findLayer(f.model.layerAt(1))->visible);
    CHECK(f.model.setData(f.model.index(1, LayerModel::Locked), Qt::Checked, Qt::CheckStateRole));
    CHECK(f.drawing.findLayer(f.model.layerAt(1))->locked);
    // Made current: shown and unlocked in the same step.
    CHECK(f.model.setCurrent(1));
    CHECK(f.drawing.currentLayer() == f.model.layerAt(1));
    CHECK(checked(f.model, 1, LayerModel::Current));
    CHECK(checked(f.model, 1, LayerModel::Visible));
    CHECK_FALSE(checked(f.model, 1, LayerModel::Locked));
    CHECK(f.model.deleteLayer(2));
    CHECK(f.model.rowCount() == 2);
    CHECK(f.undo.count() == 8);

    // Undone one by one, the table follows.
    f.undo.undo(); // the delete
    CHECK(f.model.rowCount() == 3);
    f.undo.undo(); // the current
    CHECK(f.drawing.currentLayer() == LayerId{});
    CHECK(checked(f.model, 0, LayerModel::Current));
    CHECK(checked(f.model, 1, LayerModel::Locked));
    f.undo.undo(); // locked
    f.undo.undo(); // hidden
    CHECK(checked(f.model, 1, LayerModel::Visible));
    f.undo.undo(); // the color
    CHECK(f.drawing.findLayer(f.model.layerAt(1))->color == Color{});
    f.undo.undo(); // the name
    CHECK(cell(f.model, 1, LayerModel::Name).toString() == QStringLiteral("Layer1"));
    f.undo.undo();
    f.undo.undo();
    CHECK(f.model.rowCount() == 1);
    f.undo.redo();
    CHECK(f.model.rowCount() == 2);
    CHECK(cell(f.model, 1, LayerModel::Name).toString() == QStringLiteral("Layer1"));
}

TEST_CASE("the layer model tells the refusals and changes nothing", "[app][layers]")
{
    Fixture f;
    QStringList refused;
    QObject::connect(&f.model, &LayerModel::refused,
                     [&refused](const QString& message) { refused.append(message); });
    REQUIRE(f.model.addLayer());
    const LayerId beams = f.model.layerAt(1);
    addLine(f.drawing, beams);
    addLine(f.drawing, beams);
    const int steps = f.undo.count();

    CHECK_FALSE(f.model.deleteLayer(1));
    REQUIRE(refused.count() == 1);
    CHECK(refused.takeFirst() ==
          QStringLiteral("The layer has 2 entity(ies) and cannot be deleted."));
    CHECK_FALSE(f.model.deleteLayer(0));
    CHECK(refused.takeFirst() == QStringLiteral("The layer \"0\" cannot be renamed or deleted."));
    CHECK_FALSE(
        f.model.setData(f.model.index(0, LayerModel::Visible), Qt::Unchecked, Qt::CheckStateRole));
    CHECK(refused.takeFirst() ==
          QStringLiteral("The current layer cannot be deleted, hidden or locked."));
    CHECK_FALSE(
        f.model.setData(f.model.index(1, LayerModel::Name), QStringLiteral("  "), Qt::EditRole));
    CHECK(refused.takeFirst() == QStringLiteral("A layer needs a name."));
    CHECK_FALSE(
        f.model.setData(f.model.index(1, LayerModel::Name), QStringLiteral("0"), Qt::EditRole));
    CHECK(refused.takeFirst() == QStringLiteral("Another layer already has that name."));

    CHECK(f.undo.count() == steps);
    CHECK(f.model.rowCount() == 2);
    CHECK(f.drawing.findLayer(LayerId{})->visible);
    // Nothing that changes nothing: no step, no refusal.
    CHECK(f.model.setCurrent(0));
    CHECK(f.undo.count() == steps);
    CHECK(refused.isEmpty());
    CHECK(LayerModel::refusalText(LayerProblem{.reason = LayerRefusal::UnknownLayer}) ==
          QStringLiteral("The layer no longer exists."));
}

TEST_CASE("the layer model follows a drawing changed outside it", "[app][layers]")
{
    Fixture f;
    const auto edit = fem::geom::addLayer(f.drawing, "Columns", Color{});
    REQUIRE(edit.has_value());
    f.drawing.apply(*edit);
    CHECK(f.model.rowCount() == 1);
    f.model.refresh();
    REQUIRE(f.model.rowCount() == 2);
    CHECK(cell(f.model, 1, LayerModel::Name).toString() == QStringLiteral("Columns"));
    CHECK(f.model.rowOf(f.model.layerAt(1)) == 1);
    CHECK(f.model.rowOf(LayerId{99}) == -1);
}
