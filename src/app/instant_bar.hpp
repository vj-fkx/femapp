#pragma once

// Feature 034 (design 034 §4.7; REQ-034-15): the instant of a transient
// result shown: a slider and a number over all the instants, its time, and
// the playback: first, previous, play or pause, next, last, in a loop or
// not, in the seconds chosen from the first instant to the last.

#include <QElapsedTimer>
#include <QTimer>
#include <QWidget>

#include <vector>

class QDoubleSpinBox;
class QLabel;
class QSlider;
class QSpinBox;
class QToolButton;

namespace fem::app {

class InstantBar : public QWidget
{
    Q_OBJECT

public:
    explicit InstantBar(QWidget* parent = nullptr);

    // The times of the instants (increasing), and the one shown; stops the
    // playback. No signal.
    void setTimes(std::vector<double> times, int index);
    [[nodiscard]] int index() const noexcept { return m_index; }
    [[nodiscard]] bool isPlaying() const noexcept { return m_playing; }
    // Another instant shown, chosen elsewhere; no signal.
    void setIndex(int index);

    // Playing, the first step waits for shown() too.
    void setPlaying(bool playing);
    // The instant chosen last is on the screen: while playing, the next one
    // is asked for when its time comes, never before (REQ-034-15).
    void shown();

signals:
    void indexChosen(int index);
    void playingChanged(bool playing);

protected:
    void changeEvent(QEvent* event) override;

private:
    void choose(int index); // tells indexChosen
    void moveTo(int index); // the playback goes on from there
    void advance();
    void restartClock();
    void showIndex();
    void showIcons();
    // The seconds from the first instant when the instant is due.
    [[nodiscard]] double due(int index) const;

    std::vector<double> m_times;
    int m_index = 0;
    bool m_playing = false;
    bool m_waiting = false; // for shown()
    QTimer m_timer;         // until the next instant
    QElapsedTimer m_clock;  // since the instant m_from was shown
    int m_from = 0;
    QSlider* m_slider = nullptr;
    QSpinBox* m_number = nullptr;
    QLabel* m_time = nullptr;
    QToolButton* m_first = nullptr;
    QToolButton* m_previous = nullptr;
    QToolButton* m_play = nullptr;
    QToolButton* m_next = nullptr;
    QToolButton* m_last = nullptr;
    QToolButton* m_loop = nullptr;
    QDoubleSpinBox* m_length = nullptr;
};

} // namespace fem::app
