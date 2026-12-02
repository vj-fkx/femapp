// Feature 014 (T16; design §5.7): the unsaved changes of the project and its
// file (REQ-014-05, 06, 20; AC-5, AC-12).

#include "project_session.hpp"

#include <QUndoCommand>
#include <QUndoStack>

#include <catch2/catch_test_macros.hpp>

#include <memory>
#include <vector>

namespace {

using fem::app::ProjectSession;
using fem::io::ProjectFormat;

// An edit of the drawing or the document, as the stack sees one.
class Edit : public QUndoCommand
{
public:
    explicit Edit(int& value)
        : m_value(value)
    {}
    void redo() override { ++m_value; }
    void undo() override { --m_value; }

private:
    int& m_value;
};

// The values a signal of the session told, in order.
template <typename T>
struct Told
{
    std::vector<T> values;
    [[nodiscard]] int count() const { return static_cast<int>(values.size()); }
    [[nodiscard]] bool isEmpty() const { return values.empty(); }
    T takeFirst()
    {
        T first = values.front();
        values.erase(values.begin());
        return first;
    }
};

std::unique_ptr<Told<bool>> modifiedOf(ProjectSession& session)
{
    auto told = std::make_unique<Told<bool>>();
    QObject::connect(&session, &ProjectSession::modifiedChanged,
                     [t = told.get()](bool m) { t->values.push_back(m); });
    return told;
}

std::unique_ptr<Told<QString>> pathsOf(ProjectSession& session)
{
    auto told = std::make_unique<Told<QString>>();
    QObject::connect(&session, &ProjectSession::pathChanged,
                     [t = told.get()](const QString& p) { t->values.push_back(p); });
    return told;
}

void edit(QUndoStack& undo, int& value)
{
    undo.push(std::make_unique<Edit>(value).release());
}

} // namespace

TEST_CASE("an edit marks the project, saving and undoing to the save clear it", "[app][project]")
{
    QUndoStack undo;
    ProjectSession session(&undo);
    auto modified = modifiedOf(session);
    int value = 0;

    CHECK_FALSE(session.isModified());
    edit(undo, value);
    CHECK(session.isModified());
    REQUIRE(modified->count() == 1);
    CHECK(modified->takeFirst());

    session.saved(QStringLiteral("C:/work/frame.femapp"), ProjectFormat::Binary);
    CHECK_FALSE(session.isModified());
    REQUIRE(modified->count() == 1);
    CHECK_FALSE(modified->takeFirst());

    // Undo is an edit too, and redo back to the save is none again.
    undo.undo();
    CHECK(session.isModified());
    undo.redo();
    CHECK_FALSE(session.isModified());

    // Two edits, and undoing both is back to the save.
    edit(undo, value);
    edit(undo, value);
    CHECK(session.isModified());
    undo.undo();
    CHECK(session.isModified());
    undo.undo();
    CHECK_FALSE(session.isModified());
    CHECK(value == 1);
}

TEST_CASE("a new mesh or result marks the project, and undo does not clear it", "[app][project]")
{
    QUndoStack undo;
    ProjectSession session(&undo);
    auto modified = modifiedOf(session);
    int value = 0;

    // A new mesh: not on the stack.
    session.markChanged();
    CHECK(session.isModified());
    CHECK(modified->count() == 1);
    // An edit and its undo: the mesh is still a change.
    edit(undo, value);
    undo.undo();
    CHECK(session.isModified());
    // Twice is told once.
    session.markChanged();
    CHECK(modified->count() == 1);

    session.saved(QStringLiteral("frame.femapp"), ProjectFormat::Binary);
    CHECK_FALSE(session.isModified());
    // A new result.
    session.markChanged();
    CHECK(session.isModified());
    CHECK(modified->count() == 3);
}

TEST_CASE("moving the camera does not mark the project", "[app][project]")
{
    // The camera goes with the view when saving, but nothing tells the
    // session it moved: only the stack and markChanged do (REQ-014-06).
    QUndoStack undo;
    ProjectSession session(&undo);
    auto modified = modifiedOf(session);
    session.saved(QStringLiteral("frame.femapp"), ProjectFormat::Binary);
    CHECK_FALSE(session.isModified());
    CHECK(modified->isEmpty());
    CHECK(undo.count() == 0);
}

TEST_CASE("the format starts binary, Save keeps it and Save As changes it", "[app][project]")
{
    QUndoStack undo;
    ProjectSession session(&undo);
    auto paths = pathsOf(session);

    CHECK(session.path().isEmpty());
    CHECK(session.format() == ProjectFormat::Binary);
    CHECK(session.windowTitle() == QStringLiteral("Untitled[*] \u2014 femapp"));

    // Save As to text.
    session.saved(QStringLiteral("C:/work/frame.femapp.json"), ProjectFormat::Text);
    CHECK(session.format() == ProjectFormat::Text);
    CHECK(session.windowTitle() == QStringLiteral("frame.femapp.json[*] \u2014 femapp"));
    REQUIRE(paths->count() == 1);
    CHECK(paths->takeFirst() == QStringLiteral("C:/work/frame.femapp.json"));

    // Save with the same format and path: no new path.
    session.saved(QStringLiteral("C:/work/frame.femapp.json"), ProjectFormat::Text);
    CHECK(session.format() == ProjectFormat::Text);
    CHECK(paths->isEmpty());

    // Save As back to binary.
    session.saved(QStringLiteral("C:/work/frame.femapp"), ProjectFormat::Binary);
    CHECK(session.format() == ProjectFormat::Binary);
    CHECK(session.windowTitle() == QStringLiteral("frame.femapp[*] \u2014 femapp"));
}

TEST_CASE("reset takes the state of another project", "[app][project]")
{
    QUndoStack undo;
    ProjectSession session(&undo);
    int value = 0;
    edit(undo, value);
    REQUIRE(session.isModified());

    // Open: the file's path and format, no changes.
    session.reset(QStringLiteral("D:/old.femapp.json"), ProjectFormat::Text, false);
    CHECK_FALSE(session.isModified());
    CHECK(session.path() == QStringLiteral("D:/old.femapp.json"));
    CHECK(session.format() == ProjectFormat::Text);

    // Recovery: linked to the original file, with changes to save.
    session.reset(QStringLiteral("D:/old.femapp"), ProjectFormat::Binary, true);
    CHECK(session.isModified());
    session.saved(session.path(), session.format());
    CHECK_FALSE(session.isModified());

    // New: Untitled, binary.
    session.reset(QString(), ProjectFormat::Binary, false);
    CHECK(session.path().isEmpty());
    CHECK(session.windowTitle() == QStringLiteral("Untitled[*] \u2014 femapp"));
}
