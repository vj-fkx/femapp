#include "project_session.hpp"

#include <QFileInfo>
#include <QUndoStack>

namespace fem::app {

ProjectSession::ProjectSession(QUndoStack* undo, QObject* parent)
    : QObject(parent)
    , m_undo(undo)
{
    if (m_undo != nullptr) {
        // Undo and redo too: back to the clean point is no change again.
        connect(m_undo, &QUndoStack::cleanChanged, this, [this] { update(); });
    }
    m_lastModified = isModified();
}

bool ProjectSession::isModified() const
{
    return m_changed || (m_undo != nullptr && !m_undo->isClean());
}

void ProjectSession::markChanged()
{
    m_changed = true;
    update();
}

void ProjectSession::saved(const QString& path, io::ProjectFormat format)
{
    m_format = format;
    m_changed = false;
    if (m_undo != nullptr) {
        m_undo->setClean();
    }
    setPath(path);
    update();
}

void ProjectSession::reset(const QString& path, io::ProjectFormat format, bool modified)
{
    m_format = format;
    m_changed = modified;
    if (m_undo != nullptr) {
        m_undo->setClean();
    }
    setPath(path);
    update();
}

QString ProjectSession::windowTitle() const
{
    const QString name = m_path.isEmpty() ? tr("Untitled") : QFileInfo(m_path).fileName();
    return name + QStringLiteral("[*] — femapp");
}

void ProjectSession::update()
{
    const bool modified = isModified();
    if (modified != m_lastModified) {
        m_lastModified = modified;
        emit modifiedChanged(modified);
    }
}

void ProjectSession::setPath(const QString& path)
{
    if (path != m_path) {
        m_path = path;
        emit pathChanged(m_path);
    }
}

} // namespace fem::app
