#include "time_function_editor.hpp"

#include "time_function_text.hpp"

#include <QComboBox>
#include <QDialog>
#include <QDialogButtonBox>
#include <QFontDatabase>
#include <QFontMetrics>
#include <QFormLayout>
#include <QLabel>
#include <QLineEdit>
#include <QPainter>
#include <QPalette>
#include <QPlainTextEdit>
#include <QPolygonF>
#include <QPushButton>
#include <QVBoxLayout>

#include <algorithm>
#include <utility>

namespace fem::app {

namespace {

using Kind = core::TimeFunction::Kind;
using Point = core::TimeFunction::Point;

constexpr int kMargin = 6;
constexpr int kTableHeight = 150;

QString shortNumber(double value)
{
    return QString::number(value, 'g', 4);
}

} // namespace

TimeFunctionPreview::TimeFunctionPreview(QWidget* parent)
    : QWidget(parent)
{
    setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
}

void TimeFunctionPreview::setCurve(std::vector<Point> curve)
{
    m_curve = std::move(curve);
    update();
}

QSize TimeFunctionPreview::sizeHint() const
{
    return {360, 150};
}

QSize TimeFunctionPreview::minimumSizeHint() const
{
    return {200, 100};
}

void TimeFunctionPreview::paintEvent(QPaintEvent* /*event*/)
{
    QPainter painter(this);
    painter.fillRect(rect(), palette().base());
    if (m_curve.empty()) {
        return;
    }
    // The zero is always in sight.
    double lowest = 0.0;
    double highest = 0.0;
    for (const Point& point : m_curve) {
        lowest = std::min(lowest, point.value);
        highest = std::max(highest, point.value);
    }
    if (highest <= lowest) {
        highest = 1.0;
    }
    const double first = std::min(0.0, m_curve.front().time);
    const double last = std::max(m_curve.back().time, first + 1e-300);

    const QFontMetrics metrics(font());
    const QString top = shortNumber(highest);
    const QString bottom = shortNumber(lowest);
    const int labels = std::max({metrics.horizontalAdvance(top), metrics.horizontalAdvance(bottom),
                                 metrics.horizontalAdvance(QStringLiteral("0"))});
    const QRectF plot =
        QRectF(rect()).adjusted(labels + 2 * kMargin, kMargin + (metrics.ascent() / 2.0),
                                -2 * kMargin, -kMargin - metrics.height());
    if (plot.width() <= 0.0 || plot.height() <= 0.0) {
        return;
    }
    const auto x = [&](double time) {
        return plot.left() + (time - first) / (last - first) * plot.width();
    };
    const auto y = [&](double value) {
        return plot.bottom() - (value - lowest) / (highest - lowest) * plot.height();
    };

    // The frame of the values, the zero line and the labels.
    QColor faint = palette().text().color();
    faint.setAlphaF(0.25F);
    painter.setPen(faint);
    painter.drawLine(QPointF(plot.left(), y(highest)), QPointF(plot.right(), y(highest)));
    painter.drawLine(QPointF(plot.left(), y(lowest)), QPointF(plot.right(), y(lowest)));
    painter.drawLine(plot.topLeft(), plot.bottomLeft());
    painter.setPen(palette().text().color());
    painter.drawLine(QPointF(plot.left(), y(0.0)), QPointF(plot.right(), y(0.0)));
    const auto valueLabel = [&](double value, const QString& text) {
        painter.drawText(
            QRectF(0.0, y(value) - metrics.height() / 2.0, plot.left() - kMargin, metrics.height()),
            Qt::AlignRight | Qt::AlignVCenter, text);
    };
    if (highest > 0.0) {
        valueLabel(highest, top);
    }
    if (lowest < 0.0) {
        valueLabel(lowest, bottom);
    }
    // The zero, unless it would cover another label.
    if (y(0.0) - y(highest) >= metrics.height() || highest <= 0.0) {
        if (lowest >= 0.0 || y(lowest) - y(0.0) >= metrics.height()) {
            valueLabel(0.0, QStringLiteral("0"));
        }
    }
    const QRectF times(plot.left(), plot.bottom() + 2.0, plot.width(), metrics.height());
    painter.drawText(times, Qt::AlignLeft | Qt::AlignTop,
                     shortNumber(first) + QStringLiteral(" s"));
    painter.drawText(times, Qt::AlignRight | Qt::AlignTop,
                     shortNumber(last) + QStringLiteral(" s"));

    painter.setRenderHint(QPainter::Antialiasing);
    painter.setPen(QPen(palette().highlight().color(), 2.0));
    QPolygonF line;
    line.reserve(static_cast<qsizetype>(m_curve.size()));
    for (const Point& point : m_curve) {
        line << QPointF(x(point.time), y(point.value));
    }
    painter.drawPolyline(line);
}

TimeFunctionEditor::TimeFunctionEditor(const core::TimeFunction& function, QWidget* parent)
    : QWidget(parent)
    // NOLINTBEGIN(cppcoreguidelines-owning-memory): owned by their Qt parent.
    , m_kind(new QComboBox(this))
    , m_start(new QLineEdit(exactText(function.start), this))
    , m_duration(new QLineEdit(exactText(function.duration), this))
    , m_frequency(new QLineEdit(exactText(function.frequency), this))
    , m_phase(new QLineEdit(exactText(function.phase), this))
    , m_tableHint(new QLabel(this))
    , m_table(new QPlainTextEdit(this))
    , m_preview(new TimeFunctionPreview(this))
    , m_status(new QLabel(this))
{
    m_kind->addItems(timeFunctionNames());
    m_kind->setCurrentIndex(static_cast<int>(function.kind));
    m_tableHint->setText(tr("Time (s) and value, a point on each line: type them or paste two "
                            "columns. Two equal times are a jump."));
    m_tableHint->setWordWrap(true);
    m_table->setPlainText(timeTableText(function.points));
    m_table->setFont(QFontDatabase::systemFont(QFontDatabase::FixedFont));
    m_table->setLineWrapMode(QPlainTextEdit::NoWrap);
    m_table->setTabChangesFocus(false);
    m_table->setMinimumHeight(kTableHeight);
    m_status->setWordWrap(true);

    auto* layout = new QVBoxLayout(this);
    layout->setContentsMargins(0, 0, 0, 0);
    m_form = new QFormLayout;
    // NOLINTEND(cppcoreguidelines-owning-memory)
    layout->addLayout(m_form);
    m_form->addRow(tr("&Function:"), m_kind);
    m_form->addRow(tr("&Start (s):"), m_start);
    m_form->addRow(tr("&Duration (s):"), m_duration);
    m_form->addRow(tr("F&requency (Hz):"), m_frequency);
    m_form->addRow(tr("&Phase (rad):"), m_phase);
    layout->addWidget(m_tableHint);
    layout->addWidget(m_table, 1);
    layout->addWidget(m_preview, 1);
    layout->addWidget(m_status);

    connect(m_kind, &QComboBox::currentIndexChanged, this, &TimeFunctionEditor::read);
    for (QLineEdit* line : {m_start, m_duration, m_frequency, m_phase}) {
        connect(line, &QLineEdit::textChanged, this, &TimeFunctionEditor::read);
    }
    connect(m_table, &QPlainTextEdit::textChanged, this, &TimeFunctionEditor::read);
    read();
}

void TimeFunctionEditor::read()
{
    core::TimeFunction typed;
    typed.kind = static_cast<Kind>(std::max(0, m_kind->currentIndex()));
    const bool table = typed.kind == Kind::Table;
    const bool harmonic = typed.kind == Kind::Harmonic;
    m_form->setRowVisible(m_start, usesStart(typed.kind));
    m_form->setRowVisible(m_duration, usesDuration(typed.kind));
    m_form->setRowVisible(m_frequency, harmonic);
    m_form->setRowVisible(m_phase, harmonic);
    m_table->setVisible(table);
    m_tableHint->setVisible(table);

    m_problem.clear();
    const auto number = [this](const QLineEdit* line, const QString& name, double& value) {
        if (const auto got = exactNumber(line->text())) {
            value = *got;
        } else if (m_problem.isEmpty()) {
            m_problem = tr("%1: a number was expected, with a point for the decimals.").arg(name);
        }
    };
    if (usesStart(typed.kind)) {
        number(m_start, tr("Start"), typed.start);
    }
    if (usesDuration(typed.kind)) {
        number(m_duration, tr("Duration"), typed.duration);
    }
    if (harmonic) {
        number(m_frequency, tr("Frequency"), typed.frequency);
        number(m_phase, tr("Phase"), typed.phase);
    }
    if (table) {
        TimeTable read = parseTimeTable(m_table->toPlainText());
        typed.points = std::move(read.points);
        m_problem = read.problem;
    }
    if (m_problem.isEmpty()) {
        m_problem = timeFunctionProblem(typed);
    }
    m_function = std::move(typed);

    const bool valid = m_problem.isEmpty();
    m_preview->setCurve(valid ? previewCurve(m_function) : std::vector<Point>{});
    m_status->setStyleSheet(valid ? QString() : QStringLiteral("color: #d04040;"));
    m_status->setText(!valid  ? m_problem
                      : table ? tr("%1 points, from %2 s to %3 s; the last value stays after them.")
                                    .arg(m_function.points.size())
                                    .arg(shortNumber(m_function.points.front().time),
                                         shortNumber(m_function.points.back().time))
                              : tr("The loads, or the motion of the base, times this value."));
    emit changed();
}

std::optional<core::TimeFunction> chooseTimeFunction(QWidget* parent, const QString& title,
                                                     const core::TimeFunction& function)
{
    QDialog dialog(parent);
    dialog.setWindowTitle(title);
    // NOLINTBEGIN(cppcoreguidelines-owning-memory): owned by the dialog.
    auto* layout = new QVBoxLayout(&dialog);
    auto* editor = new TimeFunctionEditor(function, &dialog);
    auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, &dialog);
    // NOLINTEND(cppcoreguidelines-owning-memory)
    layout->addWidget(editor, 1);
    layout->addWidget(buttons);
    QObject::connect(buttons, &QDialogButtonBox::accepted, &dialog, &QDialog::accept);
    QObject::connect(buttons, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);
    const auto check = [editor, buttons] {
        buttons->button(QDialogButtonBox::Ok)->setEnabled(editor->problem().isEmpty());
    };
    QObject::connect(editor, &TimeFunctionEditor::changed, &dialog, check);
    check();
    dialog.resize(440, 520);
    if (dialog.exec() != QDialog::Accepted || !editor->problem().isEmpty()) {
        return std::nullopt;
    }
    return editor->function();
}

} // namespace fem::app
