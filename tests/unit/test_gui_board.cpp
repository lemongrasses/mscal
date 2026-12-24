// The calibration board as it is set, drawn beside the form and in the moving pictures (offscreen, no data).
// MSCAL_GUI_SHOTS=<folder> keeps the pictures.

#include <gtest/gtest.h>

#include <cstdlib>

#include <QComboBox>
#include <QDoubleSpinBox>
#include <QGroupBox>
#include <QImage>
#include <QPainter>
#include <QSpinBox>

#include <opencv2/imgproc.hpp>

#include "gui.hpp"
#include "gui_test_util.hpp"
#include "look.hpp"
#include "mscal/targets/target.hpp"

namespace mscal::gui {
namespace {

const Json kSquares = {{"type", "checkerboard"}, {"rows", 6}, {"cols", 9}, {"square_size_m", 0.03}};
const Json kGrid = {{"type", "aprilgrid"}, {"tag_rows", 6}, {"tag_cols", 6}, {"tag_size_m", 0.066}, {"tag_spacing", 0.30303}};
const Json kSeveral = {{"type", "checkerboard_set"}, {"square_size_m", 0.0995}, {"min_corners", 12}};

void keep(const char* name, QWidget& w) {
  if (const char* dir = std::getenv("MSCAL_GUI_SHOTS"); dir && *dir) EXPECT_TRUE(w.grab().save(QString("%1/%2.png").arg(dir, name)));
}

// A board of 30 px squares with its paper, turned about the middle of a grey picture.
cv::Mat drawn_board(int rows, int cols, double degrees) {
  constexpr int kPx = 30, kSize = 720;
  cv::Mat flat(kSize, kSize, CV_8U, cv::Scalar(110));
  const int w = (cols + 1) * kPx, h = (rows + 1) * kPx, x0 = (kSize - w) / 2, y0 = (kSize - h) / 2;
  cv::rectangle(flat, cv::Rect(x0 - kPx, y0 - kPx, w + 2 * kPx, h + 2 * kPx), cv::Scalar(235), cv::FILLED);
  for (int r = 0; r <= rows; ++r) {
    for (int c = r % 2; c <= cols; c += 2) cv::rectangle(flat, cv::Rect(x0 + c * kPx, y0 + r * kPx, kPx, kPx), cv::Scalar(25), cv::FILLED);
  }
  cv::Mat turned;
  cv::warpAffine(flat, turned, cv::getRotationMatrix2D({(kSize - 1) / 2.0F, (kSize - 1) / 2.0F}, degrees, 1), flat.size(), cv::INTER_AREA, cv::BORDER_REPLICATE);
  return turned;
}

QStringList texts(const TargetPicture& p) {
  QStringList t;
  for (const auto& x : p.written()) t << x.text;
  return t;
}

// What a person counts and measures on the real board: squares or tags, and the print from its first edge to its last.
TEST(BoardLook, SaysWhatCanBeCountedAndMeasured) {
  const BoardLook squares = BoardLook::of(kSquares);
  EXPECT_TRUE(squares.stated);
  EXPECT_EQ(squares.count(), "10 × 7 squares");  // one more than the inner corners each way
  EXPECT_EQ(squares.size(), "300 × 210 mm");
  const BoardLook grid = BoardLook::of(kGrid);
  EXPECT_EQ(grid.kind, BoardLook::Kind::Tags);
  EXPECT_EQ(grid.count(), "6 × 6 tags");
  EXPECT_EQ(grid.size(), "496 × 496 mm");  // 6 x 66 mm and 5 x 20 mm
  const BoardLook several = BoardLook::of(kSeveral);
  EXPECT_EQ(several.kind, BoardLook::Kind::Several);
  EXPECT_TRUE(several.count().isEmpty() && several.size().isEmpty());  // no count is set, so none is claimed
  // Not a whole number of millimetres: as it is, not rounded to one that is not there.
  EXPECT_EQ(BoardLook::of({{"type", "checkerboard"}, {"rows", 6}, {"cols", 8}, {"square_size_m", 0.02987}}).size(), "268.83 × 209.09 mm");
  // Nothing set, or something that cannot be a board: an example, with no count.
  for (const Json& none : {Json(), Json{{"type", "checkerboard"}, {"rows", 0}, {"cols", 9}, {"square_size_m", 0.03}}, Json{{"type", "circles"}}}) {
    const BoardLook b = BoardLook::of(none);
    EXPECT_FALSE(b.stated) << none;
    EXPECT_TRUE(b.count().isEmpty() && b.size().isEmpty()) << none;
    EXPECT_EQ(b.why.isEmpty(), none.is_null()) << none;
  }
}

// The drawing shows one way to hold the board and does not ask for it: the corners are found however it is turned in the picture.
TEST(BoardLook, ABoardIsFoundHoweverItIsTurned) {
  for (const auto& [rows, cols] : {std::pair(6, 9), std::pair(8, 9), std::pair(9, 9)}) {
    auto detector = targets::make_detector(targets::Checkerboard{rows, cols, 0.03});
    ASSERT_TRUE(detector.ok());
    for (int degrees = 0; degrees < 360; degrees += 15) {
      const cv::Mat board = drawn_board(rows, cols, degrees);
      const auto found = detector.value()->detect(board);
      EXPECT_EQ(found.ids.size(), static_cast<std::size_t>(rows * cols)) << rows << " x " << cols << " turned by " << degrees;
    }
  }
}

// Every square of the drawing is there and in its place: what is counted on it is what is set.
TEST(TargetPicture, DrawsEverySquareAndTagThatIsSet) {
  ui_test::App app;
  put_on_look();
  TargetPicture p;
  p.resize(560, 620);
  const auto dark = [](const QImage& i, const QPointF& at) { return qGray(i.pixel(at.toPoint())) < 90; };
  for (const auto& [across, down] : {std::pair(9, 6), std::pair(9, 9), std::pair(9, 8), std::pair(2, 2), std::pair(4, 11)}) {
    SCOPED_TRACE(std::to_string(across) + " x " + std::to_string(down) + " inner corners");
    p.set_target({{"type", "checkerboard"}, {"rows", down}, {"cols", across}, {"square_size_m", 0.03}});
    const QImage drawn = p.grab().toImage();
    const QRectF at = p.board_at();
    const BoardLook& b = p.look();
    const double k = at.width() / (b.wide() + 2 * b.margin());
    int wrong = 0;
    for (int r = 0; r <= down; ++r) {
      for (int c = 0; c <= across; ++c) wrong += dark(drawn, at.center() + k * QPointF(c + 0.5 - b.wide() / 2, r + 0.5 - b.high() / 2)) != ((r + c) % 2 == 0);
    }
    EXPECT_EQ(wrong, 0);
    // Outside the print there is only paper, so none can be counted too many.
    for (const double x : {-0.5 * b.wide() - 0.4 * b.margin(), 0.5 * b.wide() + 0.4 * b.margin()}) {
      for (int r = 0; r <= down; ++r) EXPECT_FALSE(dark(drawn, at.center() + k * QPointF(x, r + 0.5 - b.high() / 2)));
    }
  }
  p.set_target(kGrid);
  const QImage drawn = p.grab().toImage();
  const BoardLook& b = p.look();
  const double k = p.board_at().width() / (b.wide() + 2 * b.margin());
  const auto on = [&](double x, double y) { return p.board_at().center() + k * QPointF(x - b.wide() / 2, y - b.high() / 2); };
  const double pitch = 1 + b.gap;
  for (int r = 0; r < 6; ++r) {
    for (int c = 0; c < 6; ++c) {
      EXPECT_TRUE(dark(drawn, on(c * pitch + 0.06, r * pitch + 0.5))) << r << " " << c;        // the black edge of the tag
      if (c < 5) EXPECT_FALSE(dark(drawn, on(c * pitch + 1 + b.gap / 2, r * pitch + 0.5)));     // the paper between two
      if (c < 5 && r < 5) EXPECT_TRUE(dark(drawn, on((c + 1) * pitch - b.gap / 2, (r + 1) * pitch - b.gap / 2)));  // a small square
    }
  }
}

// Whatever is typed: all of it inside, nothing on anything else, the counts beside the board.
TEST(TargetPicture, IsWholeForEveryBoardThatCanBeTyped) {
  ui_test::App app;
  put_on_look();
  TargetPicture p;
  std::vector<std::pair<std::string, Json>> boards{{"squares", kSquares}, {"grid", kGrid}, {"several", kSeveral}};
  const auto squares = [](int rows, int cols, double size) { return Json{{"type", "checkerboard"}, {"rows", rows}, {"cols", cols}, {"square_size_m", size}}; };
  const auto tags = [](int rows, int cols, double size, double gap, int border) {
    return Json{{"type", "aprilgrid"}, {"tag_rows", rows}, {"tag_cols", cols}, {"tag_size_m", size}, {"tag_spacing", gap}, {"tag_border_bits", border}};
  };
  boards.insert(boards.end(), {{"squares_9x9", squares(9, 9, 0.03)}, {"squares_8x9", squares(8, 9, 0.03)}, {"squares_100x100", squares(100, 100, 1.0)},
                               {"squares_2x100", squares(2, 100, 0.03)}, {"squares_100x2", squares(100, 2, 0.02987)}, {"squares_2x2", squares(2, 2, 0.001)},
                               {"grid_1x1", tags(1, 1, 0.1, 0.3, 1)}, {"grid_no_gap", tags(6, 6, 0.088, 0, 2)}, {"grid_wide_gap", tags(4, 5, 0.05, 2, 0)},
                               {"grid_1x50", tags(1, 50, 0.01234, 0.30303, 2)}, {"grid_50x50", tags(50, 50, 1.0, 0.3, 1)}, {"nothing", Json()}});
  for (const QSize& size : {p.sizeHint(), QSize(p.sizeHint().width(), 2 * p.sizeHint().height()), QSize(2 * p.sizeHint().width(), p.sizeHint().height())}) {
    p.resize(size);
    for (const auto& [name, board] : boards) {
      SCOPED_TRACE(name + " at " + std::to_string(size.width()) + " x " + std::to_string(size.height()));
      p.set_target(board);
      const auto written = p.written();
      const QRectF all(QPointF(0, 0), QSizeF(size));
      EXPECT_TRUE(all.contains(p.board_at())) << p.board_at().width() << " x " << p.board_at().height();
      for (std::size_t i = 0; i < written.size(); ++i) {
        EXPECT_TRUE(all.contains(written[i].at)) << written[i].text.toStdString();
        EXPECT_FALSE(written[i].at.intersects(p.board_at())) << written[i].text.toStdString();
        const QRectF need = QFontMetricsF(written[i].type).boundingRect(written[i].at, Qt::AlignHCenter | Qt::AlignTop | Qt::TextWordWrap, written[i].text);
        EXPECT_LE(need.width(), written[i].at.width() + 0.5) << written[i].text.toStdString();
        EXPECT_LE(need.height(), written[i].at.height() + 0.5) << written[i].text.toStdString();
        for (std::size_t k = i + 1; k < written.size(); ++k) EXPECT_FALSE(written[i].at.intersects(written[k].at)) << written[i].text.toStdString() << " | " << written[k].text.toStdString();
      }
      if (size == p.sizeHint()) keep(("target_" + name).c_str(), p);
    }
  }
}

// The editor tells once of every change, whatever it was, and keeps the digits of a ratio that is not a round one.
TEST(TargetPicture, TheEditorTellsOfEveryChange) {
  ui_test::App app;
  put_on_look();
  TargetEditor ed;
  int told = 0;
  QObject::connect(&ed, &TargetEditor::changed, &ed, [&] { ++told; });
  ed.set_value(kGrid);
  EXPECT_EQ(told, 1);
  EXPECT_EQ(ed.value()["tag_spacing"], 0.30303);  // three digits would make it 0.303: 0.15 mm in five gaps
  const auto spin = [&](double value) -> QDoubleSpinBox* {
    for (auto* x : ed.findChildren<QDoubleSpinBox*>()) if (x->value() == value) return x;
    return nullptr;
  };
  ASSERT_NE(spin(0.30303), nullptr);
  EXPECT_EQ(spin(0.30303)->text(), "0.30303");
  EXPECT_EQ(spin(0.066)->text(), "0.0660");
  spin(0.30303)->setValue(0.3);
  EXPECT_EQ(told, 2);
  EXPECT_EQ(spin(0.3)->text(), "0.300");
  ed.set_value(kSquares);
  EXPECT_EQ(told, 3);
  for (auto* x : ed.findChildren<QSpinBox*>()) x->setValue(x->value() + 1);
  EXPECT_EQ(told, 9);  // the six counts, also those of the other boards
  ed.findChild<QComboBox*>()->setCurrentIndex(2);
  EXPECT_EQ(told, 10);
}

// What moves in the pictures of step 1 is the board that is set, all of it, and it is said which one that is before anything is found.
TEST(BoardPictures, ShowTheBoardThatIsSet) {
  ui_test::App app;
  put_on_look();
  const std::vector<std::pair<std::string, Json>> boards{{"example", Json()}, {"squares", kSquares}, {"squares_9x9", {{"type", "checkerboard"}, {"rows", 9}, {"cols", 9}, {"square_size_m", 0.03}}},
                                                         {"squares_8x9", {{"type", "checkerboard"}, {"rows", 8}, {"cols", 9}, {"square_size_m", 0.03}}}, {"grid", kGrid}, {"several", kSeveral},
                                                         {"flat", {{"type", "checkerboard"}, {"rows", 2}, {"cols", 11}, {"square_size_m", 0.03}}},
                                                         {"high", {{"type", "checkerboard"}, {"rows", 11}, {"cols", 4}, {"square_size_m", 0.03}}}};
  const char* dir = std::getenv("MSCAL_GUI_SHOTS");
  BoardPicture picture;
  QFont type = QApplication::font();
  type.setPointSizeF(type.pointSizeF() * 1.4);
  for (const bool tour : {false, true}) {
    picture.setFont(tour ? QApplication::font() : type);
    picture.resize(tour ? QSize(739, 583) : QSize(413, 204));  // on the page at 1280 x 800
    if (tour) picture.show_tour("Show the board like this. Hold it still each time: pictures are taken by themselves.");
    else picture.show_instruction({engine::Ask::ShowBoard});
    std::vector<QImage> seen;
    for (const auto& [name, board] : boards) {
      SCOPED_TRACE(name + (tour ? ", tour" : ", instruction"));
      const BoardLook look = BoardLook::of(board);
      picture.set_board(look);
      picture.show_at(tour ? 0.6 / 9 : 0.99);  // straight on in the middle: moving there, or held
      const QImage now = picture.grab().toImage();
      if (name != "several") {
        for (const auto& other : seen) EXPECT_NE(now, other);  // several boards are drawn as the example is: no count is set
        seen.push_back(now);
      }
      if (!tour && look.kind == BoardLook::Kind::Squares) {
        const QRectF frame = picture.frame_at();
        const double unit = 0.42 * frame.width() * std::min(1 / (look.wide() + 2 * look.margin()), 0.75 / (look.high() + 2 * look.margin()));
        int wrong = 0;
        for (int r = 0; r < look.down; ++r) {
          for (int c = 0; c < look.across; ++c) {
            const QPointF at = frame.center() + unit * QPointF(c + 0.5 - look.wide() / 2, r + 0.5 - look.high() / 2);
            wrong += (qGray(now.pixel(at.toPoint())) < 128) != ((r + c) % 2 == 0);
          }
        }
        EXPECT_EQ(wrong, 0);
      }
      if (!dir || !*dir) continue;
      QImage all(4 * picture.width() + 24, picture.height(), QImage::Format_RGB32);
      all.fill(Qt::white);
      QPainter g(&all);
      for (int i = 0; i < 4; ++i) {
        picture.show_at(tour ? std::array{0.6, 1.75, 5.8, 7.8}[static_cast<std::size_t>(i)] / 9 : std::array{0.05, 0.6, 0.75, 0.99}[static_cast<std::size_t>(i)]);
        g.drawPixmap(i * (picture.width() + 8), 0, picture.grab());
      }
      g.end();
      EXPECT_TRUE(all.save(QString("%1/%2_%3.png").arg(dir, tour ? "tour" : "show", name.c_str())));
    }
  }
  // Step 2: it stands before the camera.
  RigTour rig;
  rig.resize(739, 583);
  rig.show_tour(false, "Fix the board and turn the rig like this, for about a minute. Keep the whole board in view.",
                "Use a short, fixed exposure: automatic exposure blurs the pictures and shifts their time.");
  std::vector<QImage> seen;
  for (const auto& [name, board] : boards) {
    SCOPED_TRACE(name + ", rig");
    rig.set_board(BoardLook::of(board));
    rig.show_at(0.45);
    const QImage now = rig.grab().toImage();
    if (name != "several") {
      for (const auto& other : seen) EXPECT_NE(now, other);
      seen.push_back(now);
    }
    keep(("rig_" + name).c_str(), rig);
  }
}

// The badge that names the board is whole in the narrowest view too.
TEST(BoardPictures, TheBadgeThatNamesTheBoardIsWhole) {
  ui_test::App app;
  put_on_look();
  CollectView view;
  engine::CollectPreview p;
  p.width = 960, p.height = 600;
  p.gray.assign(960 * 600, 128);
  const QColor amber("#b06000");
  const std::string longest = "no board with " + BoardLook::of({{"type", "checkerboard"}, {"rows", 100}, {"cols", 100}, {"square_size_m", 0.03}}).count().toStdString();
  for (const int width : {360, 475, 739}) {
    SCOPED_TRACE(width);
    view.resize(width, CollectView::kLeastHeight);
    view.show();
    view.set_preview(p, longest.c_str(), amber, CollectView::Sign::NoBoard);
    QApplication::processEvents();
    const QImage now = view.grab().toImage();
    int left = now.width(), right = -1;
    for (int y = 0; y < now.height(); ++y) {
      for (int x = 0; x < now.width(); ++x) {
        if (now.pixelColor(x, y) == amber) left = std::min(left, x), right = std::max(right, x);
      }
    }
    EXPECT_GT(left, 2);
    EXPECT_LT(right, now.width() - 3);
    EXPECT_GT(right - left, 200);
    keep(("badge_" + std::to_string(width)).c_str(), view);
  }
}

// In the settings of the simple page: what is typed is drawn at once.
TEST(TargetPicture, FollowsWhatIsTypedInTheSettings) {
  ui_test::App app;
  put_on_look();
  CollectSettings s;
  s.target = kSquares;
  CollectSettingsDialog dialog(s);
  dialog.show();
  QApplication::processEvents();
  auto* picture = dialog.findChild<TargetPicture*>("target_picture");
  auto* ed = dialog.findChild<TargetEditor*>();
  ASSERT_TRUE(picture && picture->isVisible());
  EXPECT_TRUE(texts(*picture).contains("10 × 7 squares") && texts(*picture).contains("9 × 6 inner corners"));
  keep("settings_squares", dialog);
  auto* rows = ed->findChild<QSpinBox*>("target_rows");
  ASSERT_TRUE(rows && rows->value() == 6);
  rows->setValue(9);
  EXPECT_TRUE(texts(*picture).contains("10 × 10 squares")) << texts(*picture).join(" | ").toStdString();
  EXPECT_TRUE(texts(*picture).contains("300 × 300 mm"));
  const auto title = [&] {
    for (auto* g : dialog.findChildren<QGroupBox*>()) if (g->isAncestorOf(picture)) return g->title();
    return QString();
  };
  EXPECT_TRUE(title().contains("squares"));
  ed->set_value(kGrid);
  EXPECT_TRUE(title().contains("tags"));
  EXPECT_TRUE(texts(*picture).contains("6 × 6 tags"));
  QApplication::processEvents();
  keep("settings_grid", dialog);
  // The drawing takes room beside the form, not below it: with no board is the dialog higher than its form makes it.
  for (const Json& board : {kSquares, kGrid, kSeveral}) {
    ed->set_value(board);
    QApplication::processEvents();
    const int with = dialog.sizeHint().height();
    picture->parentWidget()->hide();
    EXPECT_EQ(with, dialog.sizeHint().height()) << board["type"];
    picture->parentWidget()->show();
  }
  EXPECT_LE(dialog.width(), 1016);  // the narrowest window that is looked at
  keep("settings_several", dialog);
}

}  // namespace
}  // namespace mscal::gui
