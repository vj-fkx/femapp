// Feature 041: English unless Portuguese was chosen, and a Portuguese that
// covers every text.

#include "engine_text.hpp"
#include "language.hpp"
#include "main_window.hpp"
#include "widgets_application.hpp"

#include <QAction>
#include <QCoreApplication>
#include <QDirIterator>
#include <QFile>
#include <QMenu>
#include <QRegularExpression>
#include <QSet>
#include <QSettings>
#include <QString>
#include <QStringList>
#include <QTranslator>
#include <QXmlStreamReader>

#include <catch2/catch_test_macros.hpp>

namespace {

using fem::app::engineText;
using fem::app::Language;

// Portuguese while it lives.
struct Portuguese
{
    QTranslator translator;

    Portuguese()
    {
        fem::app::test::ensureWidgetsApplication();
        REQUIRE(translator.load(QStringLiteral(FEMAPP_PT_BR_QM)));
        QCoreApplication::installTranslator(&translator);
    }
    ~Portuguese() { QCoreApplication::removeTranslator(&translator); }
    Portuguese(const Portuguese&) = delete;
    Portuguese& operator=(const Portuguese&) = delete;
};

QMenu* languageMenu(const fem::app::MainWindow& window)
{
    for (QMenu* menu : window.findChildren<QMenu*>()) {
        if (menu->title() == QStringLiteral("&Language")) {
            return menu;
        }
    }
    return nullptr;
}

// The sources with a finished translation in the .ts file.
QSet<QString> translatedSources()
{
    QFile file(QStringLiteral(FEMAPP_SOURCE_DIR "/src/app/i18n/femapp_pt_BR.ts"));
    REQUIRE(file.open(QIODevice::ReadOnly));
    QXmlStreamReader xml(&file);
    QSet<QString> found;
    QString source;
    while (!xml.atEnd()) {
        if (xml.readNext() != QXmlStreamReader::StartElement) {
            continue;
        }
        if (xml.name() == QStringLiteral("source")) {
            source = xml.readElementText();
        } else if (xml.name() == QStringLiteral("translation")) {
            const bool finished = !xml.attributes().hasAttribute(QStringLiteral("type"));
            const QString text = xml.readElementText(QXmlStreamReader::IncludeChildElements);
            if (finished && !text.trimmed().isEmpty()) {
                found.insert(source);
            }
        }
    }
    REQUIRE_FALSE(xml.hasError());
    return found;
}

// A C++ literal, or several side by side, as the text it stands for.
QString literalText(const QString& code)
{
    static const QRegularExpression piece(QStringLiteral(R"re("((?:[^"\\]|\\.)*)")re"));
    static const QRegularExpression unicode(QStringLiteral(R"re(\\u([0-9a-fA-F]{4}))re"));
    QString text;
    for (const QRegularExpressionMatch& match : piece.globalMatch(code)) {
        text += match.captured(1);
    }
    for (auto match = unicode.match(text); match.hasMatch(); match = unicode.match(text)) {
        text.replace(match.capturedStart(), match.capturedLength(),
                     QChar(match.captured(1).toUShort(nullptr, 16)));
    }
    return text.replace(QStringLiteral("\\n"), QStringLiteral("\n"))
        .replace(QStringLiteral("\\\""), QStringLiteral("\""))
        .replace(QStringLiteral("\\\\"), QStringLiteral("\\"));
}

} // namespace

TEST_CASE("the language is English until Portuguese is chosen", "[app][language]")
{
    fem::app::test::ensureWidgetsApplication();
    qputenv("FEM_RHI_BACKEND", "null");
    QSettings settings;
    settings.remove(QStringLiteral("language"));
    CHECK(fem::app::savedLanguage(settings) == Language::English);
    settings.setValue(QStringLiteral("language"), QStringLiteral("xx"));
    CHECK(fem::app::savedLanguage(settings) == Language::English);
    settings.remove(QStringLiteral("language"));

    {
        fem::app::MainWindow window;
        window.setQuietMessages(true);
        const QMenu* menu = languageMenu(window);
        REQUIRE(menu != nullptr);
        const QList<QAction*> actions = menu->actions();
        REQUIRE(actions.size() == 2);
        CHECK(actions[0]->text() == QStringLiteral("English"));
        CHECK(actions[0]->isChecked());
        actions[1]->trigger();
        const QSettings after;
        CHECK(fem::app::savedLanguage(after) == Language::Portuguese);
    }
    {
        // The choice comes back checked.
        const fem::app::MainWindow window;
        const QMenu* menu = languageMenu(window);
        REQUIRE(menu != nullptr);
        CHECK(menu->actions().at(1)->isChecked());
    }
    settings.remove(QStringLiteral("language"));
}

TEST_CASE("every text of the interface has a Portuguese translation", "[app][language][i18n]")
{
    const QSet<QString> translated = translatedSources();
    static const QRegularExpression call(
        QStringLiteral(R"re(\btr\(\s*((?:"(?:[^"\\]|\\.)*"\s*)+))re"));
    static const QRegularExpression phrase(
        QStringLiteral(R"re(QT_TRANSLATE_NOOP\(\s*"[^"]*",\s*((?:"(?:[^"\\]|\\.)*"\s*)+))re"));
    QStringList missing;
    int texts = 0;
    for (const char* folder : {"/src/app", "/src/render"}) {
        QDirIterator files(QStringLiteral(FEMAPP_SOURCE_DIR) + QLatin1String(folder),
                           {QStringLiteral("*.cpp"), QStringLiteral("*.hpp")}, QDir::Files,
                           QDirIterator::Subdirectories);
        while (files.hasNext()) {
            QFile file(files.next());
            REQUIRE(file.open(QIODevice::ReadOnly));
            const QString code = QString::fromUtf8(file.readAll());
            for (const QRegularExpression& pattern : {call, phrase}) {
                for (const QRegularExpressionMatch& match : pattern.globalMatch(code)) {
                    const QString text = literalText(match.captured(1));
                    ++texts;
                    if (!translated.contains(text)) {
                        missing << text;
                    }
                }
            }
        }
    }
    CHECK(texts > 1500);
    INFO(missing.join(QStringLiteral("\n")).toStdString());
    CHECK(missing.isEmpty());
}

TEST_CASE("the messages of the engine in Portuguese", "[app][language][i18n]")
{
    fem::app::test::ensureWidgetsApplication();
    const char* noDof = "Restraint 3: the node 1 has no dof w (it only belongs to 2D bars).";
    CHECK(engineText(noDof) == QString::fromUtf8(noDof));

    const Portuguese portuguese;
    CHECK(engineText(noDof) ==
          QStringLiteral("Apoio 3: o nó 1 não tem o grau de liberdade w (só pertence a "
                         "barras 2D)."));
    // A name of the user is never translated.
    CHECK(engineText("Material \"the node 1 has no dof\": the Young's modulus must be given and "
                     "positive.") ==
          QStringLiteral("Material \"the node 1 has no dof\": o módulo de elasticidade deve ser "
                         "dado e positivo."));
    CHECK(engineText("Assignment 1: material \"steel\" does not exist.") ==
          QStringLiteral("Atribuição 1: o material \"steel\" não existe."));
    CHECK(engineText("The mesh has no group \"wind side\" of lines, surfaces or volumes.") ==
          QStringLiteral("A malha não tem o grupo \"wind side\" de linhas, superfícies ou "
                         "volumes."));
    // What is not known stays, and no word is cut.
    CHECK(engineText("windmill 12 ascending") == QStringLiteral("windmill 12 ascending"));
}
