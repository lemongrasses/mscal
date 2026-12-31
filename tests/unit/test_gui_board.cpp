// The calibration board as it is set, drawn beside the form and in the moving pictures (offscreen, no data).
// MSCAL_GUI_SHOTS=<folder> keeps the pictures.

#include <gtest/gtest.h>

#include <cstdlib>

#include <QComboBox>
#include <QDialogButtonBox>
#include <QDoubleSpinBox>
#include <QGroupBox>
#include <QImage>
#include <QLabel>
#include <QPainter>
#include <QPushButton>
#include <QSpinBox>
#include <QToolButton>

#include <opencv2/imgproc.hpp>

#include "aprilgrid_scene.hpp"
#include "gui.hpp"
#include "gui_test_util.hpp"
#include "look.hpp"
#include "mscal/targets/target.hpp"

namespace mscal::gui {
namespace {

const Json kSquares = {{"type", "checkerboard"}, {"rows", 6}, {"cols", 9}, {"square_size_m", 0.03}};
const Json kGrid = {{"type", "aprilgrid"}, {"tag_rows", 6}, {"tag_cols", 6}, {"tag_size_m", 0.066}, {"tag_spacing", 0.30303}};
// ADR-0013: a print that is not to the same scale both ways.
const Json kTwoSizes = {{"type", "checkerboard"}, {"rows", 8}, {"cols", 9}, {"col_spacing_m", 0.05975}, {"row_spacing_m", 0.06}};
// Its squares twice as high as wide: what is drawn as if they were square is seen here, 0.4 % is not.
const Json kOblong = {{"type", "checkerboard"}, {"rows", 5}, {"cols", 8}, {"col_spacing_m", 0.03}, {"row_spacing_m", 0.06}};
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
  EXPECT_EQ(squares.count(), "6 × 9 inner corners");  // rows first, as the form asks for them
  EXPECT_EQ(squares.size(), "210 × 300 mm");
  const BoardLook grid = BoardLook::of(kGrid);
  EXPECT_EQ(grid.kind, BoardLook::Kind::Tags);
  EXPECT_EQ(grid.count(), "6 × 6 tags");
  EXPECT_EQ(grid.size(), "496 × 496 mm");  // 6 x 66 mm and 5 x 20 mm
  const BoardLook several = BoardLook::of(kSeveral);
  EXPECT_EQ(several.kind, BoardLook::Kind::Several);
  EXPECT_TRUE(several.count().isEmpty() && several.size().isEmpty());  // no count is set, so none is claimed
  // Not a whole number of millimetres: as it is, not rounded to one that is not there.
  EXPECT_EQ(BoardLook::of({{"type", "checkerboard"}, {"rows", 6}, {"cols", 8}, {"square_size_m", 0.02987}}).size(), "209.09 × 268.83 mm");
  // Two sizes: in its real proportions. What was measured is between the corners, so no size of the whole print is claimed.
  const BoardLook oblong = BoardLook::of(kOblong);
  EXPECT_TRUE(oblong.stated);
  EXPECT_DOUBLE_EQ(oblong.wide(), 9);
  EXPECT_DOUBLE_EQ(oblong.high(), 12);
  EXPECT_EQ(oblong.along_cols(), "210 mm");
  EXPECT_EQ(oblong.along_rows(), "240 mm");
  EXPECT_EQ(oblong.count(), "5 × 8 inner corners");
  EXPECT_TRUE(oblong.size().isEmpty());
  EXPECT_EQ(BoardLook::words(kTwoSizes), "Checkerboard, 8 × 9 inner corners, 478 mm along the 9 and 420 mm along the 8");
  EXPECT_EQ(BoardLook::words(kSquares), "Checkerboard, 6 × 9 inner corners, 30 mm squares");
  EXPECT_EQ(BoardLook::words(kGrid), "AprilGrid, 6 × 6 tags of 66 mm");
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
  {  // two sizes: each square in its place, and the lines of the measure over the outermost inner corners
    p.set_target(kOblong);
    const QImage drawn = p.grab().toImage();
    const BoardLook& b = p.look();
    const QRectF at = p.board_at();
    const double k = at.width() / (b.wide() + 2 * b.margin());
    int wrong = 0;
    for (int r = 0; r < b.down; ++r) {
      for (int c = 0; c < b.across; ++c) wrong += dark(drawn, at.center() + k * QPointF(c + 0.5 - b.wide() / 2, 2 * (r + 0.5) - b.high() / 2)) != ((r + c) % 2 == 0);
    }
    EXPECT_EQ(wrong, 0);
    const auto orange = [&](const QPointF& x) {
      for (int i = -1; i <= 1; ++i) {
        for (int j = -1; j <= 1; ++j) {
          const QColor c = drawn.pixelColor(x.toPoint() + QPoint(i, j));
          if (c.red() > 200 && c.green() > 110 && c.green() < 190 && c.blue() < 90) return true;
        }
      }
      return false;
    };
    const double left = at.center().x() - k * (b.wide() / 2 - 1), right = at.center().x() + k * (b.wide() / 2 - 1), up = at.top() - 8;
    const double top = at.center().y() - k * (b.high() / 2 - 2), foot = at.center().y() + k * (b.high() / 2 - 2), side = at.left() - 8;
    EXPECT_TRUE(orange({left + 2, up}) && orange({right - 2, up}) && !orange({left - 6, up}) && !orange({right + 6, up}));
    EXPECT_TRUE(orange({side, top + 2}) && orange({side, foot - 2}) && !orange({side, top - 6}) && !orange({side, foot + 6}));
    EXPECT_TRUE(texts(p).contains("210 mm") && texts(p).contains("240 mm")) << texts(p).join(" | ").toStdString();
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
  // Two sizes, also as they are while a number is half typed.
  const auto two = [](int rows, int cols, double col, double row) { return Json{{"type", "checkerboard"}, {"rows", rows}, {"cols", cols}, {"col_spacing_m", col}, {"row_spacing_m", row}}; };
  boards.insert(boards.end(), {{"two", kTwoSizes}, {"two_oblong", kOblong}, {"two_half_typed", two(8, 9, 0.0005, 0.06)}, {"two_half_typed_other", two(8, 9, 0.05975, 0.000142857)},
                               {"two_2x100", two(2, 100, 1.0, 0.03)}, {"two_100x2", two(100, 2, 0.02987, 1.01)}, {"two_same_count", two(9, 9, 0.05, 0.06)}});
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
                                                         {"high", {{"type", "checkerboard"}, {"rows", 11}, {"cols", 4}, {"square_size_m", 0.03}}}, {"oblong", kOblong}};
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
            const QPointF at = frame.center() + unit * QPointF(c + 0.5 - look.wide() / 2, (r + 0.5) * look.tall - look.high() / 2);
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
  rig.show_tour(false, "Fix the board and turn the rig like this, for 2 minutes. Keep the whole board in view.",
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

engine::CollectPreview preview_of(engine::CaptureSession& camera, const cv::Mat& gray, double seconds) {
  devices::ImageSample x;
  x.stream = "cam0", x.encoding = "mono8", x.width = gray.cols, x.height = gray.rows, x.stamp.host_ns = std::llround(1e12 + seconds * 1e9);
  x.data.assign(gray.data, gray.data + gray.total());
  const auto f = camera.push(x).value();
  engine::CollectPreview p;
  p.width = gray.cols, p.height = gray.rows, p.gray = x.data, p.corners = f.corners, p.detected = f.detected, p.board = f.board;
  return p;
}

// Step 2 needs most of the board in every picture: which edge it goes over is marked there, and the badge says when too little is left.
TEST(CollectViewEdges, ShowWhereTheBoardGoesOn) {
  using Sign = CollectView::Sign;
  using Edges = CollectView::Edges;
  using engine::CollectKind;
  ui_test::App app;
  put_on_look();
  auto camera = engine::CaptureSession::live(Json::parse(testing::kSeenGrid)).value();
  CollectView view;
  view.resize(739, 583);
  view.show();
  struct Place {
    const char* name;
    double x, y;
    QString says;
    Sign sign;
    Edges edges;
    std::array<bool, 4> marked;
  };
  const QString part = "only part of the board", all = "board found";
  const std::vector<Place> places{{"whole", 470, 300, all, Sign::Board, Edges::Unmarked, {}},
                                  {"near_top", 470, 130, all, Sign::Board, Edges::Near, {false, false, true, false}},
                                  {"over_top", 470, 10, part, Sign::PartOfBoard, Edges::Over, {false, false, true, false}},
                                  {"over_bottom", 470, 610, part, Sign::PartOfBoard, Edges::Over, {false, false, false, true}},
                                  {"over_left", 10, 300, part, Sign::PartOfBoard, Edges::Over, {true, false, false, false}},
                                  {"over_right", 960, 300, part, Sign::PartOfBoard, Edges::Over, {false, true, false, false}},
                                  {"over_corner", 60, 80, part, Sign::PartOfBoard, Edges::Over, {true, false, true, false}}};
  double t = 0;
  const auto show = [&](const engine::CollectPreview& p, CollectKind kind) {
    const auto said = said_of(p, {}, kind);
    view.set_preview(p, said.badge, said.color, said.sign, said.edges);
    QApplication::processEvents();
    return said;
  };
  // Of the orange along each edge of the picture, further in than the thin line that comes before the band.
  const auto marked = [&] {
    const QImage now = view.grab().toImage();
    const double k = std::min(view.width() / 960.0, (view.height() - 40) / 600.0), w = 960 * k, h = 600 * k, x0 = (view.width() - w) / 2, y0 = (view.height() - 40 - h) / 2;
    const auto share = [&](QPointF from, QPointF to) {
      int n = 0;
      for (int i = 0; i < 200; ++i) {
        const QColor c = now.pixelColor((from + (i + 0.5) / 200 * (to - from)).toPoint());
        n += c.red() > 200 && c.green() > 110 && c.green() < 190 && c.blue() < 60 ? 1 : 0;
      }
      return n / 200.0;
    };
    const double in = 9;
    return std::array<double, 4>{share({x0 + in, y0 + 60}, {x0 + in, y0 + h - 60}), share({x0 + w - in, y0 + 60}, {x0 + w - in, y0 + h - 60}), share({x0 + 60, y0 + in}, {x0 + w - 60, y0 + in}),
                                 share({x0 + 60, y0 + h - in}, {x0 + w - 60, y0 + h - in})};
  };
  for (const auto& place : places) {
    SCOPED_TRACE(place.name);
    const auto p = preview_of(*camera, testing::seen_grid(place.x, place.y), t += 2);
    ASSERT_TRUE(p.detected);
    EXPECT_EQ(p.board.beyond, place.marked);
    const auto said = show(p, CollectKind::CameraImu);
    EXPECT_EQ(said.badge, place.says);
    EXPECT_EQ(static_cast<int>(said.sign), static_cast<int>(place.sign));
    EXPECT_EQ(static_cast<int>(said.edges), static_cast<int>(place.edges));
    keep((std::string("edge_") + place.name).c_str(), view);
    const auto orange = marked();
    for (std::size_t k = 0; k < 4; ++k) {
      if (place.edges == Edges::Over && place.marked[k]) EXPECT_GT(orange[k], 0.6) << k;
      else EXPECT_LT(orange[k], 0.05) << k;
    }
    // In step 1 parts of an AprilGrid are wanted: nothing of all that.
    const auto first = show(p, CollectKind::CameraIntrinsics);
    EXPECT_EQ(first.badge, all);
    EXPECT_EQ(static_cast<int>(first.edges), static_cast<int>(Edges::Unmarked));
    for (const double x : marked()) EXPECT_LT(x, 0.05);
  }
  // Gone over the edge: marked as long as that is known, with the words for no board.
  const cv::Mat empty(600, 960, CV_8U, cv::Scalar(200));
  auto p = preview_of(*camera, empty, t += 0.2);
  auto said = show(p, CollectKind::CameraImu);
  EXPECT_EQ(said.badge, "no board");
  EXPECT_EQ(static_cast<int>(said.edges), static_cast<int>(Edges::Over));
  keep("edge_gone", view);
  EXPECT_GT(marked()[0], 0.6);
  said = show(preview_of(*camera, empty, t += 2), CollectKind::CameraImu);
  EXPECT_EQ(static_cast<int>(said.edges), static_cast<int>(Edges::Unmarked));
  // All of it in the picture and half of it not read: not the camera's fault, so nothing points anywhere.
  p = {}, p.width = 960, p.height = 600, p.gray.assign(960 * 600, 128), p.detected = true, p.board.found = 0.5, p.board.in_view = 1, p.board.needed = 2.0 / 3;
  said = show(p, CollectKind::CameraImu);
  EXPECT_EQ(said.badge, "only part of the board read");
  EXPECT_EQ(static_cast<int>(said.edges), static_cast<int>(Edges::Unmarked));
  EXPECT_EQ(show(p, CollectKind::CameraIntrinsics).badge, all);
  // A checkerboard is no use unless it is whole: a cut one is said and marked in step 1 too.
  p.detected = false, p.board = {.in_view = 0.9, .beyond = {false, true, false, false}};
  for (const auto kind : {CollectKind::CameraIntrinsics, CollectKind::CameraImu}) {
    said = show(p, kind);
    EXPECT_EQ(said.badge, part);
    EXPECT_EQ(static_cast<int>(said.edges), static_cast<int>(Edges::Over));
  }
}

// Step 2 from too near: said until there is enough, and beside it the picture marks how large the board is from where the guide's circle has room.
TEST(CollectViewSize, TooNearMarksTheRightOne) {
  using Sign = CollectView::Sign;
  using engine::CollectKind;
  ui_test::App app;
  put_on_look();
  CollectView view;
  view.resize(739, 583);
  view.show();
  engine::CollectPreview p;
  p.width = 960, p.height = 600, p.gray.assign(960 * 600, 128), p.detected = true;
  p.board = {.found = 1, .in_view = 1, .needed = 2.0 / 3, .wide = 0.32, .high = 0.52};
  engine::CollectStatus s;
  EXPECT_EQ(static_cast<int>(said_of(p, s, CollectKind::CameraImu).sign), static_cast<int>(Sign::Board));
  s.too_near = true;
  const auto said = said_of(p, s, CollectKind::CameraImu);
  EXPECT_EQ(said.badge, "too near: step back");
  EXPECT_EQ(static_cast<int>(said.sign), static_cast<int>(Sign::TooNear));
  // It comes before the edge that it leads to, which stays marked; not before a board that is not there; and it is not said once there is enough.
  auto cut = p, gone = p;
  cut.detected = false, cut.board.found = 0.3, cut.board.in_view = 0.4, cut.board.beyond = {true, false, false, false};
  EXPECT_EQ(static_cast<int>(said_of(cut, s, CollectKind::CameraImu).sign), static_cast<int>(Sign::TooNear));
  EXPECT_EQ(static_cast<int>(said_of(cut, s, CollectKind::CameraImu).edges), static_cast<int>(CollectView::Edges::Over));
  gone.detected = false, gone.board = {};
  EXPECT_EQ(static_cast<int>(said_of(gone, s, CollectKind::CameraImu).sign), static_cast<int>(Sign::NoBoard));
  s.verdict.enough = true;
  EXPECT_EQ(static_cast<int>(said_of(p, s, CollectKind::CameraImu).sign), static_cast<int>(Sign::Board));

  // All that is orange in the picture: the four corners and the arrows into them.
  const auto orange = [&](const char* name) {
    QApplication::processEvents();
    keep(name, view);
    const QImage now = view.grab().toImage();
    QRect all;
    for (int y = 0; y < now.height() - 40; ++y) {
      for (int x = 0; x < now.width(); ++x) {
        const QColor c = now.pixelColor(x, y);
        if (c.red() > 230 && c.green() > 130 && c.green() < 175 && c.blue() < 30) all |= QRect(x, y, 1, 1);
      }
    }
    return all;
  };
  const auto marked = [&](const std::optional<engine::GuidePlace>& place, Sign sign, const char* name) {
    view.set_place(place);
    view.set_preview(p, "word", QColor("#b06000"), sign);
    return orange(name);
  };
  const double wide = 739, high = 739 * 600 / 960.0;
  engine::GuidePlace rig, small;
  small.board_share = {0.15, 0.20};
  const QRect a = marked(rig, Sign::TooNear, "size_rig"), b = marked(small, Sign::TooNear, "size_small");
  EXPECT_NEAR(a.center().x(), wide / 2, 2);  // in the middle of the picture
  EXPECT_NEAR(a.center().y(), (583 - 40) / 2.0, 2);
  EXPECT_NEAR(a.width() - b.width(), (rig.board_share[0] - 0.15) * wide, 2);  // as large as it says
  EXPECT_NEAR(a.height() - b.height(), (rig.board_share[1] - 0.20) * high, 2);
  EXPECT_GT(b.width(), 0.15 * wide);
  // A long board that stands on its side is marked so.
  small.board_share = {0.30, 0.20};  // 288 x 120 px
  const QRect lying = marked(small, Sign::TooNear, "size_lying");
  EXPECT_GT(lying.width(), lying.height());
  p.board.wide = 0.16, p.board.high = 0.60;
  const QRect standing = marked(small, Sign::TooNear, "size_standing");
  EXPECT_GT(standing.height(), standing.width());
  // Only with that sign, and only when it is known.
  EXPECT_TRUE(marked(small, Sign::Board, "size_other_sign").isNull());
  EXPECT_TRUE(marked({}, Sign::TooNear, "size_unknown").isNull());
  // And not after Stop.
  EXPECT_FALSE(marked(small, Sign::TooNear, "size_before_stop").isNull());
  view.settle({});
  EXPECT_TRUE(orange("size_after_stop").isNull());
}

// The white of the found board alone counts, not what else is bright in the picture.
TEST(LightToSpare, IsMeasuredOnTheBoardsWhite) {
  auto camera = engine::CaptureSession::live(Json::parse(testing::kSeenGrid)).value();
  const cv::Mat dim = testing::seen_grid(470, 300);  // drawn with white at 210
  cv::Mat bright, lamp = dim.clone();
  dim.convertTo(bright, -1, 1.3);
  cv::rectangle(lamp, cv::Rect(0, 0, 250, 600), cv::Scalar(255), cv::FILLED);
  double t = 0;
  const auto of = [&](const cv::Mat& picture) { return BoardLight::of(preview_of(*camera, picture, t += 0.2)); };
  for (const auto& picture : {dim, lamp}) {
    const auto light = of(picture);
    ASSERT_TRUE(light);
    EXPECT_NEAR(light->white, 210, 5);
    EXPECT_LT(light->at_limit, 0.01);
  }
  const auto light = of(bright);
  ASSERT_TRUE(light);
  EXPECT_EQ(light->white, 255);
  EXPECT_GT(light->at_limit, 0.6);  // not all of it: the edges of the tags are between black and white
  EXPECT_FALSE(of(cv::Mat(600, 960, CV_8U, cv::Scalar(255))));  // no board
}

TEST(LightToSpare, IsSaidWhenItIsSoInMostPictures) {
  auto camera = engine::CaptureSession::live(Json::parse(testing::kSeenGrid)).value();
  const cv::Mat dim = testing::seen_grid(470, 300);
  cv::Mat bright;
  dim.convertTo(bright, -1, 1.3);
  const auto a = preview_of(*camera, dim, 0), b = preview_of(*camera, bright, 0.2), none = preview_of(*camera, cv::Mat(600, 960, CV_8U, cv::Scalar(255)), 0.4);
  LightWatch w;
  const auto look = [&](const engine::CollectPreview& p, int n) {
    for (int i = 0; i < n; ++i) w.look(p);
    return w.to_spare().has_value();
  };
  EXPECT_FALSE(look(b, 9));
  EXPECT_TRUE(look(b, 1));  // ten pictures say something
  EXPECT_TRUE(look(none, 100));  // without the board nothing is known, so nothing changes
  EXPECT_TRUE(look(a, 30));   // 10 of 40: a quarter
  EXPECT_EQ(w.to_spare()->white, BoardLight::of(a)->white);  // the mark follows the newest picture at once
  EXPECT_FALSE(look(a, 1));
  EXPECT_FALSE(look(b, 21));  // 50 are looked at: 31 of the last and these; not over half
  EXPECT_FALSE(look(b, 4));
  EXPECT_TRUE(look(b, 1));
}

// Under the picture, at the left: a scale from black to white with a mark at the board's white, whole or not there, and never under the badge.
TEST(LightToSpare, IsShownOnAScaleFromBlackToWhite) {
  ui_test::App app;
  put_on_look();
  CollectView view;
  engine::CollectPreview p;
  p.width = 960, p.height = 600, p.gray.assign(960 * 600, 60);
  // The orange of the mark and its arrow on the line under the picture: from where to where.
  const auto orange = [&] {
    const QImage now = view.grab().toImage();
    std::pair<int, int> x{now.width(), -1};
    for (int row = now.height() - 40; row < now.height(); ++row) {
      for (int c = 0; c < now.width(); ++c) {
        const QColor q = now.pixelColor(c, row);
        if (q.red() > 220 && q.green() > 130 && q.green() < 180 && q.blue() < 40) x = {std::min(x.first, c), std::max(x.second, c)};
      }
    }
    return x;
  };
  for (const int width : {739, 475, 360}) {
    SCOPED_TRACE(width);
    view.resize(width, width * 600 / 960 + 60);
    view.show();
    std::vector<int> marks;
    for (const char* badge : {"board found", "only part of the board read"}) {
      view.set_preview(p, badge, QColor("#188038"), CollectView::Sign::Board);
      view.set_light(std::nullopt);
      QApplication::processEvents();
      EXPECT_EQ(orange().second, -1);
      const QImage without = view.grab().toImage();
      view.set_light(BoardLight{255, 1});
      QApplication::processEvents();
      keep(("light_" + std::to_string(width) + (badge[0] == 'b' ? "" : "_long")).c_str(), view);
      marks.push_back(orange().second);
      // The badge is as it was.
      const QImage with = view.grab().toImage();
      const int from = static_cast<int>(width - 0.5 * width);
      if (badge[0] == 'b') EXPECT_EQ(without.copy(from + 100, without.height() - 40, width - from - 100, 40), with.copy(from + 100, with.height() - 40, width - from - 100, 40));
    }
    EXPECT_EQ(marks[0], marks[1]);  // it does not come and go with the words of the badge
    if (width == 739) {
      EXPECT_GT(marks[0], 0);
      view.set_light(BoardLight{180, 0});
      QApplication::processEvents();
      const auto low = orange();
      EXPECT_LT(low.first, marks[0] - 20);  // the mark went down with the white, below the frame: the arrow points the other way
      keep("light_739_low", view);
    }
  }
}

// ADR-0013. A square board has one size and nothing more to see; a second one is opened, typed as the ruler says it and drawn with where the
// ruler goes. What was loaded and not touched is handed back to the last digit.
TEST(TargetPicture, TwoSquareSizesAreTypedAsTheRulerSaysThem) {
  ui_test::App app;
  put_on_look();
  CollectSettings s;
  s.target = {{"type", "checkerboard"}, {"rows", 8}, {"cols", 9}, {"square_size_m", 0.06}};
  CollectSettingsDialog dialog(s);
  dialog.show();
  QApplication::processEvents();
  auto* ed = dialog.findChild<TargetEditor*>();
  auto* picture = dialog.findChild<TargetPicture*>("target_picture");
  auto* two = ed->findChild<QToolButton*>("target_two");
  auto *cols = ed->findChild<QSpinBox*>("target_cols"), *rows = ed->findChild<QSpinBox*>("target_rows");
  auto *along_cols = ed->findChild<QDoubleSpinBox*>("target_along_cols"), *along_rows = ed->findChild<QDoubleSpinBox*>("target_along_rows");
  const auto labelled = [&](const QString& words) {
    for (auto* l : ed->findChildren<QLabel*>()) if (l->isVisible() && l->text() == words) return true;
    return false;
  };
  EXPECT_FALSE(two->isChecked() || along_cols->isVisible() || along_rows->isVisible());
  EXPECT_TRUE(labelled("Square size [m]"));
  EXPECT_TRUE(texts(*picture).contains("540 × 600 mm")) << texts(*picture).join(" | ").toStdString();
  keep("settings_two_closed", dialog);

  two->click();
  EXPECT_TRUE(along_cols->isVisible() && along_rows->isVisible() && !labelled("Square size [m]"));
  EXPECT_TRUE(labelled("Along the 9 corners [mm]") && labelled("Along the 8 corners [mm]"));
  EXPECT_EQ(along_cols->text(), "480");
  EXPECT_EQ(along_rows->text(), "420");
  EXPECT_EQ(ed->value(), s.target);  // two equal sizes are one
  EXPECT_TRUE(texts(*picture).contains("480 mm") && texts(*picture).contains("420 mm") && !texts(*picture).contains("540 × 600 mm"));  // where the ruler goes is shown before it is typed
  QApplication::processEvents();
  keep("settings_two_opened", dialog);

  along_cols->setValue(478);
  EXPECT_EQ(ed->value(), kTwoSizes);
  EXPECT_EQ(dialog.value().target, kTwoSizes);
  EXPECT_TRUE(texts(*picture).contains("478 mm") && texts(*picture).contains("squares 59.75 mm wide, 60 high")) << texts(*picture).join(" | ").toStdString();
  QApplication::processEvents();
  keep("settings_two_typed", dialog);
  EXPECT_LE(dialog.width(), 1016);

  // A corrected count leaves what the ruler said, and what was not typed goes on following the square size.
  cols->setValue(11);
  EXPECT_EQ(along_cols->value(), 478);
  EXPECT_EQ(ed->value()["col_spacing_m"], 0.0478);
  EXPECT_TRUE(labelled("Along the 11 corners [mm]"));
  rows->setValue(7);
  EXPECT_EQ(along_rows->value(), 360);
  EXPECT_EQ(ed->value()["row_spacing_m"], 0.06);
  cols->setValue(9), rows->setValue(8);
  EXPECT_EQ(ed->value(), kTwoSizes);

  // As they are read by the ruler to be the same: one size again, stored as ever. The two distances stay open.
  along_cols->setValue(480);
  EXPECT_EQ(ed->value(), s.target);
  EXPECT_TRUE(along_cols->isVisible());
  along_cols->setValue(478);
  two->click();
  EXPECT_EQ(ed->value(), s.target);
  EXPECT_FALSE(along_cols->isVisible());
  two->click();  // closed by mistake
  EXPECT_EQ(ed->value(), kTwoSizes);
}

TEST(TargetPicture, TwoSquareSizesThatWereLoadedAreHandedBack) {
  ui_test::App app;
  put_on_look();
  TargetEditor ed;
  auto* type = ed.findChild<QComboBox*>();
  auto* two = ed.findChild<QToolButton*>("target_two");
  auto *cols = ed.findChild<QSpinBox*>("target_cols");
  // More digits than the fields show.
  const Json fine = {{"type", "checkerboard"}, {"rows", 8}, {"cols", 9}, {"col_spacing_m", 0.0597512345}, {"row_spacing_m", 0.0600123456}};
  for (const Json& board : {kTwoSizes, fine}) {
    ed.set_value(board);
    EXPECT_TRUE(ed.by_distances());
    EXPECT_EQ(ed.value(), board);
    cols->setValue(10), cols->setValue(9);
    EXPECT_EQ(ed.value(), board);
    type->setCurrentIndex(1);  // the rig has another board too
    EXPECT_EQ(ed.value()["type"], "aprilgrid");
    EXPECT_FALSE(ed.value().contains("col_spacing_m") || ed.by_distances());
    type->setCurrentIndex(0);
    EXPECT_EQ(ed.value(), board);
  }
  two->click();  // one size: that of this board, not one that nobody typed
  EXPECT_EQ(ed.value(), (Json{{"type", "checkerboard"}, {"rows", 8}, {"cols", 9}, {"square_size_m", 0.06001}}));
  // One size with more digits than the fields show stays one when the second is only opened.
  ed.set_value({{"type", "checkerboard"}, {"rows", 8}, {"cols", 9}, {"square_size_m", 0.02987}});
  EXPECT_FALSE(two->isChecked());
  two->click();
  EXPECT_EQ(ed.value()["square_size_m"], 0.02987);
  EXPECT_FALSE(ed.value().contains("col_spacing_m"));
  ed.set_value(kSquares);
  EXPECT_FALSE(two->isChecked());
  EXPECT_EQ(ed.value(), kSquares);
}

// With as many rows as columns two sizes cannot be told apart in a picture. It is said where it is typed, and it is not taken for a square board.
TEST(TargetPicture, TwoSquareSizesWithAsManyRowsAsColumnsAreRefused) {
  ui_test::App app;
  put_on_look();
  CollectSettings s;
  s.target = kTwoSizes;
  CollectSettingsDialog dialog(s);
  dialog.show();
  auto* ed = dialog.findChild<TargetEditor*>();
  auto* why = ed->findChild<QLabel*>("target_refused");
  auto* rows = ed->findChild<QSpinBox*>("target_rows");
  auto* ok = dialog.findChild<QDialogButtonBox*>()->button(QDialogButtonBox::Ok);
  EXPECT_TRUE(ok->isEnabled() && !why->isVisible());
  rows->setValue(9);
  EXPECT_FALSE(ok->isEnabled());
  ASSERT_TRUE(why->isVisible());
  EXPECT_TRUE(why->text().contains("more corners one way") && why->toolTip().contains("as many rows as columns")) << why->text().toStdString();
  EXPECT_FALSE(targets::from_json(ed->value()).ok());  // whoever is handed it refuses it too
  EXPECT_TRUE(ed->value().contains("col_spacing_m"));
  QApplication::processEvents();
  keep("settings_two_refused", dialog);
  ed->findChild<QToolButton*>("target_two")->click();
  EXPECT_TRUE(ok->isEnabled() && !why->isVisible());  // a square board may have them
  ed->findChild<QToolButton*>("target_two")->click();
  EXPECT_FALSE(ok->isEnabled());
  rows->setValue(8);
  EXPECT_TRUE(ok->isEnabled() && !why->isVisible());
  EXPECT_EQ(ed->value(), kTwoSizes);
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
  EXPECT_TRUE(texts(*picture).contains("6 × 9 inner corners") && texts(*picture).contains("7 × 10 squares") && texts(*picture).contains("210 × 300 mm"));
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
