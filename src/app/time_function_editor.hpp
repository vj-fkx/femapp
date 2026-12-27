#pragma once

// Feature 034 (REQ-034-14): the editor of a time function, of a load case or
// of the motion of the base: its kind, the parameters the kind uses, a table
// that takes pasted text, and a preview.

#include <fem/core/time_function.hpp>

#include <QString>
#include <QWidget>

#include <optional>
#include <vector>

class QComboBox;
class QFormLayout;
class QLabel;
class QLineEdit;
class QPlainTextEdit;

namespace fem::app {

// The line of a time function, with its extremes and its times.
class TimeFunctionPreview : public QWidget
{
    Q_OBJECT

public:
    explicit TimeFunctionPreview(QWidget* parent = nullptr);

    // An empty curve shows nothing.
    void setCurve(std::vector<core::TimeFunction::Point> curve);
    [[nodiscard]] const std::vector<core::TimeFunction::Point>& curve() const { return m_curve; }

    [[nodiscard]] QSize sizeHint() const override;
    [[nodiscard]] QSize minimumSizeHint() const override;

protected:
    void paintEvent(QPaintEvent* event) override;

private:
    std::vector<core::TimeFunction::Point> m_curve;
};

class TimeFunctionEditor : public QWidget
{
    Q_OBJECT

public:
    explicit TimeFunctionEditor(const core::TimeFunction& function, QWidget* parent = nullptr);

    // The function typed, with the defaults in what its kind does not use;
    // valid while problem() is empty.
    [[nodiscard]] const core::TimeFunction& function() const { return m_function; }
    [[nodiscard]] const QString& problem() const { return m_problem; }

signals:
    void changed();

private:
    void read();

    core::TimeFunction m_function;
    QString m_problem;
    QFormLayout* m_form = nullptr;
    QComboBox* m_kind = nullptr;
    QLineEdit* m_start = nullptr;
    QLineEdit* m_duration = nullptr;
    QLineEdit* m_frequency = nullptr;
    QLineEdit* m_phase = nullptr;
    QLabel* m_tableHint = nullptr;
    QPlainTextEdit* m_table = nullptr;
    TimeFunctionPreview* m_preview = nullptr;
    QLabel* m_status = nullptr;
};

// The editor in a dialog; none when cancelled.
[[nodiscard]] std::optional<core::TimeFunction>
chooseTimeFunction(QWidget* parent, const QString& title, const core::TimeFunction& function);

} // namespace fem::app
