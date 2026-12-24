#pragma once

// How the program looks, in one place: colours, type, spacing, and the panel that says how things stand. Nothing is worked
// out here. A page says what something is (a tone, a role), this file says how that looks.

#include <QColor>
#include <QFrame>
#include <QProgressBar>
#include <QString>
#include <QStringList>

#include <vector>

class QHBoxLayout;
class QLabel;
class QVBoxLayout;

namespace mscal::gui {

// Words on a light ground, by what they say; each is read well there (4.5:1 or more). Never by colour alone: a word or a sign says it too.
// What is drawn on pictures and in plots has colours of its own.
namespace ink {
inline constexpr const char* const kGood = "#146c2e";
inline constexpr const char* const kCareful = "#945000";
inline constexpr const char* const kBad = "#b3261e";
inline constexpr const char* const kQuiet = "#545b64";
inline constexpr const char* const kPlain = "#1f2328";
inline constexpr const char* const kStep = "#1a5fd0";  // on its way, or the next thing to do
}  // namespace ink
// A note that has to be seen: the ground and the edge of a label or of a paragraph in it.
inline constexpr const char* const kCautionBox = "background:#fdf0dc;border:1px solid #945000;";
inline constexpr const char* const kFailedBox = "background:#fbe6e4;border:1px solid #b3261e;";

// Sets the widget style, the type, the palette and the style sheet of the whole program. Before the first widget is made; again does nothing.
// All of it is set here, so that it looks the same whatever desktop it runs on; only a desktop set to larger type is followed.
void put_on_look();

// A dynamic property that the style sheet selects by; "" takes it off. Roles of a QPushButton: "main" (the one next step),
// "careful" (a step that is not the plain good end), "step" (the calibrations at the top), "fold" (opens and closes a part).
// QLabel: "quiet" (what may be read last).
void set_role(QWidget* w, const QString& value, const char* name = "role");

// What kind of state a headline is. Each has a sign of its own shape beside it, so that no two are told apart by colour alone.
enum class Tone {
  Waiting,    // nothing done yet: a plain ring
  Busy,       // a ring with dots
  Open,       // not enough yet: a ring that is not closed
  Enough,     // the data, not a result: a ring with a check, not filled
  Passed,     // a result that passed: the only filled disc
  Candidate,  // passed its checks, not accepted: a dashed ring with a check
  Attention,  // something else comes first: a triangle
  Failed,     // an octagon with a cross
  Figure,     // no state, only a number: no sign
};

// The sign of a state by itself, for beside a sentence.
class StateSign : public QWidget {
 public:
  explicit StateSign(int size, QWidget* parent = nullptr) : QWidget(parent) { setFixedSize(size, size); }
  void set_tone(Tone t) { tone_ = t, update(); }

 protected:
  void paintEvent(QPaintEvent*) override;

 private:
  Tone tone_ = Tone::Waiting;
};

// Warnings that stand by a result and do not change its state: each a sentence with the sign and the ground of Attention.
class Cautions : public QWidget {
 public:
  explicit Cautions(QWidget* parent = nullptr);
  void show_lines(const QStringList& lines);  // none: hidden

 protected:
  void changeEvent(QEvent* e) override;  // the sign is as large as its words

 private:
  void fit();
  QStringList lines_;
  std::vector<StateSign*> signs_;
  QVBoxLayout* rows_;
};

// A name such as 20261223_024414_camera_intrinsics may go on to the next line at a "_": as one word it can be wider than the
// panel, and then all of the panel is laid out wrong. For what is read, not for what is copied: the marks would go with it.
QString breakable(const QString& text);

// A panel that is as high as what it holds. On top a band in the colour of the state: its sign, the headline, what to do.
// Where there is room the state and the bars are larger: who turns the rig stands two metres from the screen.
class StatePanel : public QFrame {
  Q_OBJECT
 public:
  // Takes the two labels; what else belongs on the panel goes into its layout, below them.
  StatePanel(QLabel* headline, QLabel* hint, QWidget* parent = nullptr);
  void also_large(QWidget* w) { larger_.push_back(w), fit(); }  // a part to be read from there as well
  void set_tone(Tone t);
  Tone tone() const { return tone_; }
  void set_picture(QWidget* w);      // below the headline: stands for the hint while it is shown
  void show_picture(bool on);        // off: the hint in words
  void add_sign(QWidget* w);         // beside the hint in words, one at a time; who made it shows and hides it, before set_hint()
  bool picture_asked() const { return drawn_; }
  int full_picture() const { return large_ ? 330 : 220; }  // its height where there is room
  void set_picture_room(int height);  // for the picture alone: it is not higher, and below kLeastPicture the hint is in words
  static constexpr int kLeastPicture = 90;
  void set_hint(const QString& text);  // a long one, or one beside a sign, in smaller type, so that the band stays about as high
  void set_large(bool on) { large_ = on, fit(); }  // said by who knows the room: with large type the panel itself would not get narrow again
  bool large() const { return large_; }

 private:
  void fit();
  QLabel *headline_, *hint_;
  std::vector<QWidget*> larger_;
  QFrame* band_;
  QHBoxLayout* hint_row_;
  QWidget* picture_ = nullptr;
  std::vector<QWidget*> hint_signs_;
  bool drawn_ = false;
  int room_ = 100000;  // for the picture
  StateSign* sign_;
  Tone tone_ = Tone::Waiting;
  bool large_ = false;
};

// The colours of a bar: its empty part and outline, how far it is, and the mark at its limit.
struct BarInk {
  QColor track{"#f1f3f5"}, edge{"#7f8791"}, met{"#188038"}, open{"#d97a00"}, advisory{"#7f8791"}, limit{"#1f2328"};
};

// A bar with its value written on it, in the same meaning as on the simple page.
class Bar : public QProgressBar {
 public:
  enum class State {
    Advisory,  // nothing depends on it by itself
    Open,      // required, not met yet
    Met,
    Caution,  // met, but what is missing to the end is a weakness: that part is hatched
  };
  explicit Bar(int top = 1000, QWidget* parent = nullptr);
  void show_state(State s, double limit_at = 1) { state_ = s, limit_at_ = limit_at, update(); }  // the limit is marked where it is not the end
  void show_need(double value, double need, const QString& text);  // a required one: how far it is, and met or not
  State state() const { return state_; }
  double limit_at() const { return limit_at_; }
  QSize sizeHint() const override;
  QSize minimumSizeHint() const override { return {60, sizeHint().height()}; }

 protected:
  void paintEvent(QPaintEvent*) override;

 private:
  State state_ = State::Advisory;
  double limit_at_ = 1;
};

}  // namespace mscal::gui
