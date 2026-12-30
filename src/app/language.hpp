#pragma once

// Feature 041: the language of the interface, chosen in Tools > Language and
// kept in QSettings. English unless Portuguese was chosen, whatever the
// language of the system.

#include <cstdint>

class QCoreApplication;
class QSettings;

namespace fem::app {

enum class Language : std::uint8_t { English, Portuguese };

// REQ-041-01, 03: the language kept; English when there is none, or one this
// version does not know.
[[nodiscard]] Language savedLanguage(const QSettings& settings);
void saveLanguage(QSettings& settings, Language language);

// REQ-041-01, 04, 05: installs the translations and sets the default locale,
// the one of the numbers and dates shown. Before any widget is made.
void applyLanguage(QCoreApplication& app, Language language);

} // namespace fem::app
