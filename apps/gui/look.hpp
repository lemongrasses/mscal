#pragma once

// How the program looks, in one place: colours, type, spacing, and the panel that says how things stand. Nothing is worked
// out here. A page says what something is (a tone, a role), this file says how that looks.

#include <QColor>
#include <QFrame>
#include <QString>

#include <vector>

class QLabel;

namespace mscal::gui {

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
};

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
  void set_hint(const QString& text);  // a long one in smaller type, so that the band stays about as high
  void set_large(bool on) { large_ = on, fit(); }  // said by who knows the room: with large type the panel itself would not get narrow again
  bool large() const { return large_; }

 private:
  class Sign;
  void fit();
  QLabel *headline_, *hint_;
  std::vector<QWidget*> larger_;
  QFrame* band_;
  Sign* sign_;
  Tone tone_ = Tone::Waiting;
  bool large_ = false;
};

// The colours of a bar: its empty part and outline, how far it is, and the mark at its limit.
struct BarInk {
  QColor track{"#f1f3f5"}, edge{"#7f8791"}, met{"#188038"}, open{"#d97a00"}, advisory{"#7f8791"}, limit{"#1f2328"};
};

}  // namespace mscal::gui
