#pragma once

// REQ-005-31, 016-27: one change of the drawing in the shared undo history,
// a finished drafting command or a change of the layer panel. REQ-017-32:
// with lineage, the child of a step whose next child changes the targets of
// the document (redone in order, undone in reverse).

#include <fem/geom/drawing.hpp>

#include <QString>
#include <QUndoCommand>

#include <utility>

namespace fem::app {

class DrawingUndoCommand : public QUndoCommand
{
public:
    // `applied`: the edit already changed the drawing (a drafting command),
    // so the first redo, which push() makes, does nothing.
    DrawingUndoCommand(geom::Drawing& drawing, geom::DrawingEdit edit, const QString& text,
                       bool applied, QUndoCommand* parent = nullptr)
        : QUndoCommand(text, parent)
        , m_drawing(drawing)
        , m_edit(std::move(edit))
        , m_skipRedo(applied)
    {}

    void undo() override { m_drawing.revert(m_edit); }

    void redo() override
    {
        if (m_skipRedo) {
            m_skipRedo = false;
            return;
        }
        m_drawing.apply(m_edit);
    }

private:
    geom::Drawing& m_drawing;
    geom::DrawingEdit m_edit;
    bool m_skipRedo;
};

} // namespace fem::app
