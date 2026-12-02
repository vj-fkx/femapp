#pragma once

// Feature 014 (design §5.7; REQ-014-05, 06, 20): the file of the open
// project, its format, and whether it has unsaved changes.

#include <fem/io/project.hpp>

#include <QObject>
#include <QString>

class QUndoStack;

namespace fem::app {

class ProjectSession : public QObject
{
    Q_OBJECT

public:
    explicit ProjectSession(QUndoStack* undo, QObject* parent = nullptr);

    // Empty: Untitled, not saved yet.
    [[nodiscard]] const QString& path() const noexcept { return m_path; }
    // Binary for a new project; Save keeps it and Save As may change it
    // (REQ-014-20).
    [[nodiscard]] io::ProjectFormat format() const noexcept { return m_format; }

    // An edit on the undo stack since the clean point, or a change that does
    // not go through it: a new mesh, a new result, a display option. Moving
    // the camera is not a change (REQ-014-06).
    [[nodiscard]] bool isModified() const;
    void markChanged();

    // The project was written to `path` in `format`: the stack's clean point
    // is here, and the marker is off.
    void saved(const QString& path, io::ProjectFormat format);
    // New, Open and recovery: another project, with its own state.
    void reset(const QString& path, io::ProjectFormat format, bool modified);

    // "frame.femapp[*] — femapp", for QWidget::setWindowModified.
    [[nodiscard]] QString windowTitle() const;

signals:
    void modifiedChanged(bool modified);
    void pathChanged(const QString& path);

private:
    // Emits modifiedChanged when isModified() is no longer m_lastModified.
    void update();
    void setPath(const QString& path);

    QUndoStack* m_undo = nullptr;
    QString m_path;
    io::ProjectFormat m_format = io::ProjectFormat::Binary;
    bool m_changed = false;
    bool m_lastModified = false;
};

} // namespace fem::app
