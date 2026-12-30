#include "language.hpp"

#include <QCoreApplication>
#include <QLibraryInfo>
#include <QLocale>
#include <QSettings>
#include <QString>
#include <QTranslator>

namespace fem::app {

namespace {

const QString kLanguageKey = QStringLiteral("language");
const QString kEnglish = QStringLiteral("en");
const QString kPortuguese = QStringLiteral("pt_BR");

} // namespace

Language savedLanguage(const QSettings& settings)
{
    return settings.value(kLanguageKey).toString() == kPortuguese ? Language::Portuguese
                                                                  : Language::English;
}

void saveLanguage(QSettings& settings, Language language)
{
    settings.setValue(kLanguageKey, language == Language::Portuguese ? kPortuguese : kEnglish);
}

void applyLanguage(QCoreApplication& app, Language language)
{
    if (language == Language::English) {
        // The texts of the code are the English ones.
        QLocale::setDefault(QLocale(QLocale::English, QLocale::UnitedStates));
        return;
    }
    QLocale::setDefault(QLocale(QLocale::Portuguese, QLocale::Brazil));
    // NOLINTBEGIN(cppcoreguidelines-owning-memory): owned by `app`.
    // The texts of Qt itself (the buttons of the dialogs): beside the
    // executable, or where Qt is installed.
    auto* qt = new QTranslator(&app);
    const QString beside = QCoreApplication::applicationDirPath() + QStringLiteral("/translations");
    const QString installed = QLibraryInfo::path(QLibraryInfo::TranslationsPath);
    if (qt->load(QStringLiteral("qt_pt_BR"), beside) ||
        qt->load(QStringLiteral("qtbase_pt_BR"), beside) ||
        qt->load(QStringLiteral("qtbase_pt_BR"), installed)) {
        QCoreApplication::installTranslator(qt);
    }
    auto* own = new QTranslator(&app);
    if (own->load(QStringLiteral(":/i18n/femapp_pt_BR.qm"))) {
        QCoreApplication::installTranslator(own);
    }
    // NOLINTEND(cppcoreguidelines-owning-memory)
}

} // namespace fem::app
