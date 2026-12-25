#include "board_look.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <vector>

#include <opencv2/calib3d.hpp>
#include <opencv2/core/hal/intrin.hpp>
#include <opencv2/imgproc.hpp>

namespace mscal::targets::detail {
namespace {

constexpr int kSmallest = 320;        // the longer side of the smallest copy looked at has at least this many pixels
constexpr int kLeastResponse = 60;    // of a crossing; one of squares that differ by c grey levels has up to 8 c
constexpr std::size_t kMost = 2000;   // crossings kept, the strongest
constexpr int kSpan = 48;             // lines of a lattice followed at most, each way
constexpr int kLeastCorners = 9;      // a smaller lattice says nothing

// 16 pixels on a circle of radius 5, 22.5 degrees apart.
constexpr int kRadius = 5;
constexpr std::array<std::array<int, 2>, 16> kCircle = {{{5, 0}, {5, 2}, {4, 4}, {2, 5}, {0, 5}, {-2, 5}, {-4, 4}, {-5, 2},
                                                         {-5, 0}, {-5, -2}, {-4, -4}, {-2, -5}, {0, -5}, {2, -5}, {4, -4}, {5, -2}}};

// How much each pixel looks like a point where four squares meet: on a circle around it, opposite pixels are alike and those a
// quarter turn apart are not (Bennett and Lasenby, "ChESS - Quick and robust detection of chess-board features", 2014; written
// from the paper's description).
cv::Mat crossing_response(const cv::Mat& img) {
  cv::Mat out(img.size(), CV_16S, cv::Scalar(0));
  std::array<std::ptrdiff_t, 16> at{};
  const auto step = static_cast<std::ptrdiff_t>(img.step);
  for (std::size_t k = 0; k < 16; ++k) at[k] = kCircle[k][1] * step + kCircle[k][0];
  for (int y = kRadius; y < img.rows - kRadius; ++y) {
    const auto* p = img.ptr<uchar>(y);
    auto* o = out.ptr<short>(y);
    int x = kRadius;
#if CV_SIMD128
    const auto load = [&](std::ptrdiff_t offset) { return cv::v_reinterpret_as_s16(cv::v_load_expand(p + x + offset)); };
    for (; x + 8 + kRadius <= img.cols; x += 8) {
      std::array<cv::v_int16x8, 16> a;
      for (std::size_t k = 0; k < 16; ++k) a[k] = load(at[k]);
      cv::v_uint16x8 quarter = cv::v_setzero_u16(), half = cv::v_setzero_u16();
      cv::v_int16x8 ring = cv::v_setzero_s16();
      for (std::size_t k = 0; k < 4; ++k) {
        const cv::v_int16x8 one = a[k] + a[k + 8], other = a[k + 4] + a[k + 12];
        quarter += cv::v_abs(one - other);
        half += cv::v_abs(a[k] - a[k + 8]) + cv::v_abs(a[k + 4] - a[k + 12]);
        ring += one + other;
      }
      const cv::v_int16x8 centre = load(-1) + load(1) + load(-step) + load(step);
      const cv::v_uint16x8 mean = cv::v_abs(ring - cv::v_shl<2>(centre));
      cv::v_store(o + x, cv::v_reinterpret_as_s16(quarter) - cv::v_reinterpret_as_s16(half) - cv::v_reinterpret_as_s16(mean));
    }
#endif
    for (; x < img.cols - kRadius; ++x) {
      const auto a = [&](std::size_t k) { return static_cast<int>(p[x + at[k]]); };
      int quarter = 0, half = 0, ring = 0;
      for (std::size_t k = 0; k < 4; ++k) {
        quarter += std::abs(a(k) + a(k + 8) - a(k + 4) - a(k + 12));
        half += std::abs(a(k) - a(k + 8)) + std::abs(a(k + 4) - a(k + 12));
        ring += a(k) + a(k + 4) + a(k + 8) + a(k + 12);
      }
      o[x] = static_cast<short>(quarter - half - std::abs(ring - 4 * (p[x - 1] + p[x + 1] + p[x - step] + p[x + step])));
    }
  }
  return out;
}

// A point where four squares meet.
struct Crossing {
  cv::Point2f p;
  int response = 0;
  float contrast = 0;                  // bright less dark squares [grey levels]
  std::array<cv::Point2f, 4> edge{};   // directions of the four edges, by angle; the squares lie between them
  bool bright = false;                 // the square between edge[0] and edge[1]
  bool used = false;                   // in a lattice already
};

// From the circle around a candidate: exactly four changes between bright and dark, two and two opposite.
bool describe(const cv::Mat& img, int x, int y, Crossing& c) {
  std::array<float, 16> raw{}, v{};
  float mean = 0;
  for (std::size_t k = 0; k < 16; ++k) raw[k] = img.at<uchar>(y + kCircle[k][1], x + kCircle[k][0]);
  for (std::size_t k = 0; k < 16; ++k) {
    v[k] = (raw[(k + 15) % 16] + 2 * raw[k] + raw[(k + 1) % 16]) / 4;
    mean += v[k] / 16;
  }
  std::array<float, 4> angle{};
  std::size_t n = 0;
  float bright = 0, dark = 0;
  int brights = 0;
  constexpr float kStep = static_cast<float>(CV_PI / 8);
  for (std::size_t k = 0; k < 16; ++k) {
    const float a = v[k] - mean, b = v[(k + 1) % 16] - mean;
    if (a > 0) bright += v[k], ++brights;
    else dark += v[k];
    if ((a > 0) == (b > 0)) continue;
    if (n == 4) return false;
    if (n == 0) c.bright = b > 0;
    angle[n++] = (static_cast<float>(k) + a / (a - b)) * kStep;
  }
  if (n != 4) return false;
  constexpr float kPi = static_cast<float>(CV_PI);
  if (std::abs(angle[2] - angle[0] - kPi) > 0.7f || std::abs(angle[3] - angle[1] - kPi) > 0.7f) return false;
  c.contrast = bright / static_cast<float>(brights) - dark / static_cast<float>(16 - brights);
  for (std::size_t k = 0; k < 4; ++k) c.edge[k] = {std::cos(angle[k]), std::sin(angle[k])};
  return true;
}

std::vector<Crossing> find_crossings(const cv::Mat& img) {
  const cv::Mat response = crossing_response(img);
  std::vector<Crossing> out;
  for (int y = kRadius; y < img.rows - kRadius; ++y) {
    const auto* r = response.ptr<short>(y);
    for (int x = kRadius; x < img.cols - kRadius; ++x) {
      if (r[x] < kLeastResponse || r[x] < r[x - 1] || r[x] <= r[x + 1]) continue;
      bool highest = true;
      for (int v = -2; v <= 2 && highest; ++v) {
        const auto* q = response.ptr<short>(y + v);
        for (int u = -2; u <= 2; ++u) highest = highest && (v < 0 || (v == 0 && u < 0) ? q[x + u] <= r[x] : (v == 0 && u == 0) || q[x + u] < r[x]);
      }
      Crossing c;
      if (!highest || !describe(img, x, y, c)) continue;
      float sum = 0, sx = 0, sy = 0;
      for (int v = -1; v <= 1; ++v) {
        for (int u = -1; u <= 1; ++u) {
          const auto w = static_cast<float>(std::max<int>(response.at<short>(y + v, x + u), 0));
          sum += w, sx += w * static_cast<float>(u), sy += w * static_cast<float>(v);
        }
      }
      c.p = {static_cast<float>(x) + sx / sum, static_cast<float>(y) + sy / sum};
      c.response = r[x];
      out.push_back(c);
    }
  }
  std::sort(out.begin(), out.end(), [](const Crossing& a, const Crossing& b) { return a.response > b.response; });
  if (out.size() > kMost) out.resize(kMost);
  return out;
}

float length(const cv::Point2f& v) { return std::sqrt(v.dot(v)); }

// The pattern of squares around one crossing, followed line by line. Positions are (i, j); the seed is in the middle.
class Lattice {
 public:
  // kNo: looked at, and not there. kOut: outside the picture, or nearer to its edge than asked for. kEdge: inside, but too near to its
  // edge to be told.
  enum State : unsigned char { kUnseen, kYes, kNo, kOut, kEdge };

  // `soft`: the picture, a little blurred. `border`: a corner nearer than this to the edge of the picture is out of it.
  Lattice(const cv::Mat& soft, std::vector<Crossing>& crossings, float border) : img_(soft), all_(crossings), border_(border) {}

  bool grow(std::size_t seed) {
    const Crossing& s = all_[seed];
    std::array<int, 4> next{};
    for (std::size_t k = 0; k < 4; ++k) next[k] = along(seed, k);
    const auto at = [&](std::size_t k) { return all_[static_cast<std::size_t>(next[k])].p; };
    // One step and the one opposite to it are much alike. Where they are not, the seed is at the board's edge and the longer one leads
    // to something else.
    for (const std::size_t k : {0u, 1u}) {
      if (next[k] < 0 || next[k + 2] < 0) continue;
      const float one = length(at(k) - s.p), other = length(at(k + 2) - s.p);
      if (std::max(one, other) > 1.6f * std::min(one, other)) next[one > other ? k : k + 2] = -1;
    }
    if ((next[0] < 0 && next[2] < 0) || (next[1] < 0 && next[3] < 0)) return false;
    step_i_ = next[0] >= 0 ? at(0) - s.p : s.p - at(2);
    step_j_ = next[1] >= 0 ? at(1) - s.p : s.p - at(3);
    bright_ = s.bright;
    set(kMid, kMid, s.p, s.contrast);
    constexpr std::array<std::array<int, 2>, 4> kTo = {{{1, 0}, {0, 1}, {-1, 0}, {0, -1}}};
    for (std::size_t k = 0; k < 4; ++k) {
      if (next[k] >= 0) set(kMid + kTo[k][0], kMid + kTo[k][1], at(k), all_[static_cast<std::size_t>(next[k])].contrast);
    }
    measured_ = corners_;
    for (bool more = true; more;) {
      more = false;
      const int i0 = std::max(i0_ - 1, 1), i1 = std::min(i1_ + 1, kSpan - 2), j0 = std::max(j0_ - 1, 1), j1 = std::min(j1_ + 1, kSpan - 2);
      for (int i = i0; i <= i1; ++i) {
        for (int j = j0; j <= j1; ++j) more = visit(i, j) || more;
      }
    }
    // A corner that was not seen may be out of the picture: whether the others say so.
    for (int i = i0_; i <= i1_; ++i) {
      for (int j = j0_; j <= j1_; ++j) {
        if (cv::Point2f q; (state(i, j) == kEdge || state(i, j) == kNo) && expected(i, j, q) && !inside(q, border_ - 1)) state_[id(i, j)] = kOut;
      }
    }
    // Four squares that look right are found in any texture, points where they meet are not: most corners must be such points.
    return corners_ >= kLeastCorners && 2 * measured_ >= corners_ && i1_ - i0_ >= 2 && j1_ - j0_ >= 2;
  }

  int corners() const { return corners_; }
  int measured() const { return measured_; }

  // A complete board of `rows` x `cols` inner corners can be in this lattice with every corner inside the picture.
  bool holds(int rows, int cols) const {
    for (int i = i0_; i + rows <= i1_ + 1; ++i) {
      for (int j = j0_; j + cols <= j1_ + 1; ++j) {
        if (fits(i, j, rows, cols)) return true;
      }
    }
    return false;
  }

  // Every corner of one was seen.
  bool complete(int rows, int cols) const {
    for (int i = i0_; i + rows <= i1_ + 1; ++i) {
      for (int j = j0_; j + cols <= j1_ + 1; ++j) {
        if (count(i, i + rows - 1, j, j + cols - 1, kYes) == rows * cols && !piece(i, j, rows, cols)) return true;
      }
    }
    return false;
  }

  void describe(BoardLook& look) const {
    // The lines of which most is there; what sticks out of them may be chance.
    int i0 = i0_, i1 = i1_, j0 = j0_, j1 = j1_;
    for (bool more = true; more && i1 > i0 && j1 > j0;) {
      more = false;
      if (2 * count(i0, i0, j0, j1, kYes) < j1 - j0 + 1) ++i0, more = true;
      else if (2 * count(i1, i1, j0, j1, kYes) < j1 - j0 + 1) --i1, more = true;
      else if (2 * count(i0, i1, j0, j0, kYes) < i1 - i0 + 1) ++j0, more = true;
      else if (2 * count(i0, i1, j1, j1, kYes) < i1 - i0 + 1) --j1, more = true;
    }
    const int rows = i1 - i0 + 1, cols = j1 - j0 + 1;
    look.rows = std::min(rows, cols), look.cols = std::max(rows, cols);
    // It ends here on a side when the next line was looked at inside the picture and is not there.
    const auto ends = [&](int a0, int a1, int b0, int b1) { return 10 * count(a0, a1, b0, b1, kNo) >= 9 * (a1 - a0 + 1) * (b1 - b0 + 1); };
    look.whole = 10 * count(i0, i1, j0, j1, kYes) >= 9 * rows * cols && ends(i0 - 1, i0 - 1, j0, j1) && ends(i1 + 1, i1 + 1, j0, j1) &&
                 ends(i0, i1, j0 - 1, j0 - 1) && ends(i0, i1, j1 + 1, j1 + 1);
  }

  // The crossings on this lattice are no seeds any more.
  void claim() const {
    const float near = 0.3f * std::min(length(step_i_), length(step_j_));
    for (int i = i0_; i <= i1_; ++i) {
      for (int j = j0_; j <= j1_; ++j) {
        if (state(i, j) != kYes) continue;
        for (auto& c : all_) c.used = c.used || length(c.p - p(i, j)) < near;
      }
    }
  }

 private:
  static constexpr int kMid = kSpan / 2;
  static std::size_t id(int i, int j) { return static_cast<std::size_t>(i * kSpan + j); }
  State state(int i, int j) const { return state_[id(i, j)]; }
  bool yes(int i, int j) const { return state(i, j) == kYes; }
  bool bright_at(int i, int j) const { return bright_ == ((i + j) % 2 == 0); }  // the square from (i, j) towards (i + 1, j + 1)
  const cv::Point2f& p(int i, int j) const { return p_[id(i, j)]; }

  void set(int i, int j, const cv::Point2f& p, float contrast) {
    state_[id(i, j)] = kYes, p_[id(i, j)] = p, of_[id(i, j)] = contrast;
    i0_ = std::min(i0_, i), i1_ = std::max(i1_, i), j0_ = std::min(j0_, j), j1_ = std::max(j1_, j);
    ++corners_;
  }

  int count(int i0, int i1, int j0, int j1, State s) const {
    int n = 0;
    for (int i = i0; i <= i1; ++i) {
      for (int j = j0; j <= j1; ++j) n += state(i, j) == s ? 1 : 0;
    }
    return n;
  }

  // The pattern goes on along this line, so a board that ends beside it is a piece of a larger one.
  bool goes_on(int i0, int i1, int j0, int j1) const {
    if (i0 < 0 || j0 < 0 || i1 >= kSpan || j1 >= kSpan) return false;
    int n = 0;
    for (int i = i0; i <= i1; ++i) {
      for (int j = j0; j <= j1; ++j) n += yes(i, j) && !supposed_[id(i, j)] ? 1 : 0;
    }
    return 5 * n >= 4 * (i1 - i0 + 1) * (j1 - j0 + 1);
  }
  bool piece(int i, int j, int rows, int cols) const {
    return goes_on(i - 1, i - 1, j, j + cols - 1) || goes_on(i + rows, i + rows, j, j + cols - 1) || goes_on(i, i + rows - 1, j - 1, j - 1) ||
           goes_on(i, i + rows - 1, j + cols, j + cols);
  }

  bool fits(int i, int j, int rows, int cols) const {
    if (count(i, i + rows - 1, j, j + cols - 1, kOut) > 0 || piece(i, j, rows, cols)) return false;
    for (int r = i; r < i + rows; ++r) {
      if (2 * count(r, r, j, j + cols - 1, kYes) < cols) return false;
    }
    for (int c = j; c < j + cols; ++c) {
      if (2 * count(i, i + rows - 1, c, c, kYes) < rows) return false;
    }
    return true;
  }

  // Where the corners measured around (i, j) say that it is. False when there are too few.
  bool expected(int i, int j, cv::Point2f& q) const {
    for (const int reach : {3, 5}) {
      std::vector<cv::Point2f> board, image;
      for (int a = std::max(i - reach, i0_); a <= std::min(i + reach, i1_); ++a) {
        for (int b = std::max(j - reach, j0_); b <= std::min(j + reach, j1_); ++b) {
          if (!yes(a, b) || supposed_[id(a, b)]) continue;
          board.emplace_back(static_cast<float>(a - i), static_cast<float>(b - j));
          image.push_back(p(a, b));
        }
      }
      if (board.size() < 9) continue;
      const cv::Mat h = cv::findHomography(board, image);
      if (h.empty() || std::abs(h.at<double>(2, 2)) < 1e-9) continue;
      q = {static_cast<float>(h.at<double>(0, 2) / h.at<double>(2, 2)), static_cast<float>(h.at<double>(1, 2) / h.at<double>(2, 2))};
      return true;
    }
    return false;
  }

  bool inside(const cv::Point2f& q, float margin) const {
    return q.x >= margin && q.y >= margin && q.x <= static_cast<float>(img_.cols - 1) - margin && q.y <= static_cast<float>(img_.rows - 1) - margin;
  }
  float grey(const cv::Point2f& q) const { return img_.at<uchar>(cvRound(q.y), cvRound(q.x)); }

  // The next crossing from `from` along its edge k: the nearest one to which there is an edge, bright on the right side all the way.
  int along(std::size_t from, std::size_t k) const {
    const Crossing& s = all_[from];
    const cv::Point2f e = s.edge[k];
    const float sign = (k % 2 == 0) == s.bright ? 1.f : -1.f;
    int best = -1;
    float best_length = 1e9f;
    for (std::size_t n = 0; n < all_.size(); ++n) {
      const cv::Point2f d = all_[n].p - s.p;
      const float l = d.dot(e);
      if (l < kRadius || l >= best_length || std::abs(d.cross(e)) > 0.2f * l + 0.7f) continue;
      const cv::Point2f side = cv::Point2f(-d.y, d.x) * std::max(0.2f, 1.5f / length(d));
      bool edge = true;
      for (const float t : {0.3f, 0.5f, 0.7f}) {
        const cv::Point2f q = s.p + t * d;
        edge = edge && inside(q + side, 0) && inside(q - side, 0) && sign * (grey(q + side) - grey(q - side)) > 0.35f * s.contrast;
      }
      if (edge) best = static_cast<int>(n), best_length = l;
    }
    return best;
  }

  // How far from q along the lattice's steps a and b its four squares are looked at: near the picture's edge as far out as there is
  // picture. 0: there is not enough.
  float room(const cv::Point2f& q, const cv::Point2f& a, const cv::Point2f& b) const {
    for (const float f : {0.35f, 0.3f, 0.25f, 0.2f, 0.15f}) {
      if (inside(q + f * (a + b), 0) && inside(q - f * (a + b), 0) && inside(q + f * (a - b), 0) && inside(q - f * (a - b), 0)) return f;
    }
    return 0;
  }

  // The four squares around q: how much the darker of the bright ones is brighter than the brighter of the dark ones. `contrast`: the means.
  float squares(const cv::Point2f& q, const cv::Point2f& a, const cv::Point2f& b, bool bright, float* contrast) const {
    const float f = room(q, a, b);
    if (f <= 0) return -1;
    const float pp = grey(q + f * (a + b)), mm = grey(q - f * (a + b)), pm = grey(q + f * (a - b)), mp = grey(q - f * (a - b));
    *contrast = (pp + mm - pm - mp) / 2 * (bright ? 1.f : -1.f);
    return bright ? std::min(pp, mm) - std::max(pm, mp) : std::min(pm, mp) - std::max(pp, mm);
  }

  // Looks for the corner (i, j) where its neighbours say that it must be. True when it is there and was not known.
  bool visit(int i, int j) {
    if (yes(i, j)) return false;
    constexpr std::array<std::array<int, 2>, 4> kTo = {{{1, 0}, {0, 1}, {-1, 0}, {0, -1}}};
    unsigned char known = 0;
    for (std::size_t k = 0; k < 4; ++k) known = static_cast<unsigned char>(known | (yes(i - kTo[k][0], j - kTo[k][1]) ? 1 << k : 0));
    if (known == 0 || known == tried_[id(i, j)]) return false;
    tried_[id(i, j)] = known;
    cv::Point2f q(0, 0);
    float contrast = 0, n = 0;
    for (std::size_t k = 0; k < 4; ++k) {
      if (!(known & (1 << k))) continue;
      const int fi = i - kTo[k][0], fj = j - kTo[k][1];
      const cv::Point2f step = kTo[k][0] != 0 ? step_at(fi, fj, true) : step_at(fi, fj, false);
      q += p(fi, fj) + step * static_cast<float>(kTo[k][0] + kTo[k][1]);
      contrast += of_[id(fi, fj)];
      n += 1;
    }
    q = q / n, contrast /= n;
    const cv::Point2f a = step_at(i, j, true), b = step_at(i, j, false);
    const float size = std::min(length(a), length(b));
    if (!inside(q, border_ - 0.15f * size)) {
      state_[id(i, j)] = kOut;
      return false;
    }
    const bool bright = bright_at(i, j);
    float best = -1, found = 0;
    cv::Point2f where = q;
    const auto test = [&](const cv::Point2f& t) {
      float c = 0;
      if (const float m = squares(t, a, b, bright, &c); m > best) best = m, found = c, where = t;
    };
    float nearest = 0.3f * size;
    const Crossing* on = nullptr;
    for (const auto& c : all_) {
      if (const float d = length(c.p - q); d < nearest) nearest = d, on = &c;
    }
    const float least = std::max(0.3f * contrast, 4.f);
    if (on) test(on->p);
    const bool measured = best >= least;
    for (const float u : {0.f, -0.12f, 0.12f}) {
      for (const float v : {0.f, -0.12f, 0.12f}) {
        if (best < least) test(q + u * a + v * b);
      }
    }
    if (best < least) {
      state_[id(i, j)] = room(q, a, b) > 0 ? kNo : kEdge;
      return false;
    }
    if (!inside(where, border_ - 0.5f)) {
      state_[id(i, j)] = kOut;
      return false;
    }
    set(i, j, where, found);
    supposed_[id(i, j)] = !measured;
    measured_ += measured ? 1 : 0;
    return true;
  }

  // The step from one line to the next at (i, j): of the known pairs nearest to it, or the seed's.
  cv::Point2f step_at(int i, int j, bool along_i) const {
    const int di = along_i ? 1 : 0, dj = 1 - di;
    cv::Point2f sum(0, 0);
    float n = 0;
    int nearest = 1 << 10;
    for (int a = std::max(i - 3, 0); a <= std::min(i + 2, kSpan - 2); ++a) {
      for (int b = std::max(j - 3, 0); b <= std::min(j + 2, kSpan - 2); ++b) {
        if (!yes(a, b) || !yes(a + di, b + dj)) continue;
        const int d = std::abs(2 * (a - i) + di) + std::abs(2 * (b - j) + dj);  // of the middle of the pair, twice
        if (d > nearest) continue;
        if (d < nearest) nearest = d, sum = {0, 0}, n = 0;
        sum += p(a + di, b + dj) - p(a, b), n += 1;
      }
    }
    return n > 0 ? sum / n : along_i ? step_i_ : step_j_;
  }

  const cv::Mat& img_;
  std::vector<Crossing>& all_;
  float border_;
  bool bright_ = false;
  cv::Point2f step_i_, step_j_;
  std::array<State, kSpan * kSpan> state_{};
  std::array<unsigned char, kSpan * kSpan> tried_{};
  std::array<cv::Point2f, kSpan * kSpan> p_{};
  std::array<float, kSpan * kSpan> of_{};
  std::array<bool, kSpan * kSpan> supposed_{};
  int i0_ = kMid, i1_ = kMid, j0_ = kMid, j1_ = kMid, corners_ = 0, measured_ = 0;
};

}  // namespace

BoardLook look_for_board(const cv::Mat& gray, int rows, int cols, float border) {
  BoardLook look;
  int largest = 0;
  std::vector<cv::Mat> copies = {gray};
  while (std::max(copies.back().cols, copies.back().rows) / 2 >= kSmallest) {
    cv::Mat half;
    cv::resize(copies.back(), half, {}, 0.5, 0.5, cv::INTER_AREA);
    copies.push_back(half);
  }
  struct Seen {
    int corners = 0;     // measured, of the largest lattice
    bool holds = false;  // a board of the count asked for can be there
  };
  std::vector<Seen> seen(copies.size());
  for (std::size_t level = copies.size(); level-- > 0;) {
    const cv::Mat& img = copies[level];
    const auto scale = static_cast<float>(1 << level);
    auto crossings = find_crossings(img);
    cv::Mat soft;
    cv::blur(img, soft, {3, 3});
    for (std::size_t s = 0; s < crossings.size(); ++s) {
      if (crossings[s].used) continue;
      Lattice lattice(soft, crossings, border / scale);
      if (!lattice.grow(s)) continue;
      lattice.claim();
      if (lattice.corners() > largest) largest = lattice.corners(), lattice.describe(look);
      seen[level].corners = std::max(seen[level].corners, lattice.measured());
      if (!lattice.holds(rows, cols) && !lattice.holds(cols, rows)) continue;
      seen[level].holds = true;
      if (!lattice.complete(rows, cols) && !lattice.complete(cols, rows)) continue;  // some corners are missing: a larger copy may tell
      look.possible = true;
      return look;
    }
  }
  // A larger copy tells more exactly what is outside the picture, but in a blurred one it shows less of the board: the largest that shows as
  // much as any decides.
  int most = 0;
  for (const auto& s : seen) most = std::max(most, s.corners);
  look.possible = false;
  for (const auto& s : seen) {
    if (s.corners == 0 || 10 * s.corners < 9 * most) continue;
    look.possible = s.holds;
    break;
  }
  return look;
}

}  // namespace mscal::targets::detail
