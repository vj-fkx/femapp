#include "instant_bar.hpp"

#include "result_display_settings.hpp"

#include <QDoubleSpinBox>
#include <QEvent>
#include <QHBoxLayout>
#include <QIcon>
#include <QLabel>
#include <QPainter>
#include <QPixmap>
#include <QSignalBlocker>
#include <QSlider>
#include <QSpinBox>
#include <QStyle>
#include <QToolButton>
#include <QVBoxLayout>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <utility>

namespace fem::app {

namespace {

// Between two instants, at least: the window is painted meanwhile.
constexpr int kLeastWait = 10; // ms
constexpr double kMilliseconds = 1000.0;

} // namespace

InstantBar::InstantBar(QWidget* parent)
    : QWidget(parent)
{
    // NOLINTBEGIN(cppcoreguidelines-owning-memory): owned by this widget.
    auto* rows = new QVBoxLayout(this);
    auto* first = new QHBoxLayout;
    auto* second = new QHBoxLayout;
    m_slider = new QSlider(Qt::Horizontal, this);
    m_number = new QSpinBox(this);
    m_time = new QLabel(this);
    m_first = new QToolButton(this);
    m_previous = new QToolButton(this);
    m_play = new QToolButton(this);
    m_next = new QToolButton(this);
    m_last = new QToolButton(this);
    m_loop = new QToolButton(this);
    m_length = new QDoubleSpinBox(this);
    auto* label = new QLabel(tr("Instant"), this);
    auto* length = new QLabel(tr("Play in"), this);
    // NOLINTEND(cppcoreguidelines-owning-memory)
    rows->setContentsMargins(0, 0, 0, 0);

    m_slider->setObjectName(QStringLiteral("instantSlider"));
    m_number->setObjectName(QStringLiteral("instantNumber"));
    m_time->setObjectName(QStringLiteral("instantTime"));
    m_first->setObjectName(QStringLiteral("instantFirst"));
    m_previous->setObjectName(QStringLiteral("instantPrevious"));
    m_play->setObjectName(QStringLiteral("instantPlay"));
    m_next->setObjectName(QStringLiteral("instantNext"));
    m_last->setObjectName(QStringLiteral("instantLast"));
    m_loop->setObjectName(QStringLiteral("instantLoop"));
    m_length->setObjectName(QStringLiteral("instantLength"));

    const auto button = [](QToolButton* tool, const QString& tip) {
        tool->setToolTip(tip);
        tool->setAccessibleName(tip);
        tool->setAutoRaise(true);
    };
    button(m_first, tr("First instant"));
    button(m_previous, tr("Previous instant"));
    button(m_play, tr("Play"));
    button(m_next, tr("Next instant"));
    button(m_last, tr("Last instant"));
    showIcons();
    m_loop->setText(tr("Loop"));
    m_loop->setCheckable(true);
    m_loop->setChecked(true);
    m_loop->setAutoRaise(true);
    m_loop->setToolTip(tr("Start again after the last instant"));
    m_length->setRange(0.5, 600.0);
    m_length->setDecimals(1);
    m_length->setValue(5.0);
    m_length->setSuffix(QStringLiteral(" s"));
    m_length->setToolTip(tr("The seconds from the first instant to the last while playing; "
                            "instants are skipped when they do not fit"));

    first->addWidget(label);
    first->addWidget(m_slider, 1);
    first->addWidget(m_number);
    first->addWidget(m_time);
    for (QToolButton* tool : {m_first, m_previous, m_play, m_next, m_last, m_loop}) {
        second->addWidget(tool);
    }
    second->addWidget(length);
    second->addWidget(m_length);
    second->addStretch(1);
    rows->addLayout(first);
    rows->addLayout(second);

    m_timer.setSingleShot(true);
    m_timer.setTimerType(Qt::PreciseTimer);
    connect(&m_timer, &QTimer::timeout, this, &InstantBar::advance);
    connect(m_slider, &QSlider::valueChanged, this, &InstantBar::choose);
    connect(m_number, &QSpinBox::valueChanged, this, [this](int value) { choose(value - 1); });
    connect(m_first, &QToolButton::clicked, this, [this] { choose(0); });
    connect(m_previous, &QToolButton::clicked, this, [this] { choose(m_index - 1); });
    connect(m_next, &QToolButton::clicked, this, [this] { choose(m_index + 1); });
    connect(m_last, &QToolButton::clicked, this,
            [this] { choose(static_cast<int>(m_times.size()) - 1); });
    connect(m_play, &QToolButton::clicked, this, [this] { setPlaying(!m_playing); });
    connect(m_length, &QDoubleSpinBox::valueChanged, this, &InstantBar::restartClock);
    showIndex();
}

void InstantBar::showIcons()
{
    // Those of the style are black: in the color of the texts.
    const auto show = [this](QToolButton* tool, QStyle::StandardPixmap which) {
        QPixmap shape = style()->standardIcon(which).pixmap(tool->iconSize(), devicePixelRatio());
        if (!shape.isNull()) {
            QPainter painter(&shape);
            painter.setCompositionMode(QPainter::CompositionMode_SourceIn);
            painter.fillRect(shape.rect(), palette().color(QPalette::ButtonText));
        }
        tool->setIcon(QIcon(shape));
    };
    show(m_first, QStyle::SP_MediaSkipBackward);
    show(m_previous, QStyle::SP_MediaSeekBackward);
    show(m_play, m_playing ? QStyle::SP_MediaPause : QStyle::SP_MediaPlay);
    show(m_next, QStyle::SP_MediaSeekForward);
    show(m_last, QStyle::SP_MediaSkipForward);
}

void InstantBar::changeEvent(QEvent* event)
{
    QWidget::changeEvent(event);
    if (event->type() == QEvent::PaletteChange || event->type() == QEvent::StyleChange) {
        showIcons();
    }
}

void InstantBar::setTimes(std::vector<double> times, int index)
{
    setPlaying(false);
    m_times = std::move(times);
    m_index = std::clamp(index, 0, std::max(0, static_cast<int>(m_times.size()) - 1));
    showIndex();
}

void InstantBar::setIndex(int index)
{
    index = std::clamp(index, 0, std::max(0, static_cast<int>(m_times.size()) - 1));
    if (index != m_index) {
        moveTo(index);
    }
    showIndex();
}

void InstantBar::moveTo(int index)
{
    m_index = index;
    if (m_playing) {
        // From here on, once it is shown.
        m_timer.stop();
        m_waiting = true;
        m_from = m_index;
        m_clock.invalidate();
    }
}

void InstantBar::showIndex()
{
    const int count = std::max(1, static_cast<int>(m_times.size()));
    const QSignalBlocker blockSlider(m_slider);
    const QSignalBlocker blockNumber(m_number);
    m_slider->setRange(0, count - 1);
    m_slider->setPageStep(std::max(1, count / 10));
    m_slider->setValue(m_index);
    m_number->setRange(1, count);
    m_number->setSuffix(tr(" of %1").arg(count));
    m_number->setValue(m_index + 1);
    const double time = m_times.empty() ? 0.0 : m_times[static_cast<std::size_t>(m_index)];
    m_time->setText(QStringLiteral("t = %1 s").arg(formatResult(time)));
    m_first->setEnabled(m_index > 0);
    m_previous->setEnabled(m_index > 0);
    m_next->setEnabled(m_index + 1 < count);
    m_last->setEnabled(m_index + 1 < count);
    m_play->setEnabled(count > 1);
}

void InstantBar::choose(int index)
{
    index = std::clamp(index, 0, std::max(0, static_cast<int>(m_times.size()) - 1));
    if (index == m_index) {
        return;
    }
    moveTo(index);
    showIndex();
    emit indexChosen(m_index);
}

double InstantBar::due(int index) const
{
    const double span = m_times.back() - m_times.front();
    const double part =
        span > 0.0 ? (m_times[static_cast<std::size_t>(index)] - m_times.front()) / span : 1.0;
    return part * m_length->value();
}

void InstantBar::restartClock()
{
    // Another speed: from the instant shown.
    m_from = m_index;
    if (m_playing && !m_waiting) {
        m_timer.stop();
        m_clock.invalidate();
        shown();
    }
}

void InstantBar::setPlaying(bool playing)
{
    if (playing == m_playing || (playing && m_times.size() < 2)) {
        return;
    }
    m_playing = playing;
    m_timer.stop();
    showIcons();
    m_play->setToolTip(playing ? tr("Pause") : tr("Play"));
    m_play->setAccessibleName(m_play->toolTip());
    m_waiting = playing;
    m_clock.invalidate();
    m_from = m_index;
    if (playing && m_index + 1 >= static_cast<int>(m_times.size())) {
        choose(0); // from the start again
    }
    emit playingChanged(playing);
}

void InstantBar::shown()
{
    if (!m_playing || m_timer.isActive()) {
        return;
    }
    m_waiting = false;
    if (!m_clock.isValid()) {
        m_from = m_index;
        m_clock.start();
    }
    const int last = static_cast<int>(m_times.size()) - 1;
    // The last instant stays as long as the one before it.
    const double wait = (m_index < last ? due(m_index + 1) : 2.0 * due(last) - due(last - 1)) -
                        due(m_from) - static_cast<double>(m_clock.elapsed()) / kMilliseconds;
    m_timer.start(std::max(kLeastWait, static_cast<int>(std::lround(wait * kMilliseconds))));
}

void InstantBar::advance()
{
    if (!m_playing) {
        return;
    }
    const int last = static_cast<int>(m_times.size()) - 1;
    int next = 0;
    if (m_index >= last) {
        if (!m_loop->isChecked()) {
            setPlaying(false);
            return;
        }
        m_clock.invalidate(); // the clock starts when the first is shown
    } else {
        // The latest one due by now, at least the next.
        const double now =
            due(m_from) + static_cast<double>(m_clock.elapsed()) / kMilliseconds + 1e-9;
        next = m_index + 1;
        while (next < last && due(next + 1) <= now) {
            ++next;
        }
    }
    m_index = next;
    m_waiting = true;
    showIndex();
    emit indexChosen(m_index);
}

} // namespace fem::app
