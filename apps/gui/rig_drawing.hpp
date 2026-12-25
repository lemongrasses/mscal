#pragma once

// The rig as the small moving pictures draw it: the same camera in each (turn_picture.cpp, rig_tour.cpp). Parallel lines stay parallel.

#include <QPainter>
#include <QPointF>

#include <array>
#include <cmath>
#include <functional>

#include "mscal/engine/guide_circle.hpp"
#include "mscal/engine/step2_recipe.hpp"

namespace mscal::gui::rig {

using V = std::array<double, 3>;  // the camera's axes: x right, y down, z the way it looks
double dot(const V& a, const V& b);
V turned(const V& p, int axis, double angle);  // [rad]

// Where one looks from: `into` is the way one looks, `right` and `down` are the picture's.
struct Eye {
  V into, right, down;
};
Eye from_behind(double around, double above);  // [rad] past the camera at what it looks at

// The IMU's axes, wherever they are drawn as such: seen from above between x and y, x to the lower left, y to the lower right, z up. A
// right-handed set, as the arrows printed on an IMU are. In lengths of an axis, x to the right and y down.
QPointF from_above(const V& p);

// How the camera is turned about its middle.
using Turn = std::function<V(const V&)>;
Turn about(int axis, double angle);  // [rad]
// It looks at the point (x, y) of what is `far` in front of it: nodded and turned left or right at once, its top kept up.
Turn looking_at(double x, double y, double far);

// How the guide turns the rig before the board (engine::recipe), as fast as it says: the camera stays where it is and its view draws a circle; then it tilts
// sideways, and is pushed while it does. As far as it says: Stand.
struct GuideMove {
  bool circling = true;
  double out = 0, way = 0;  // the view's middle on the board: from the board's middle, by the circle's radius, and where on the circle [rad]
  int sense = 1;            // which way round, 1 or -1
  double tilt = 0;          // by the guide's, -1 to 1
  double push = 0;          // towards the board, -1 to 1
  double x() const { return out * std::cos(way); }
  double y() const { return out * std::sin(way); }
  static double seconds(int rounds, int tilts) { return rounds * engine::recipe::kRoundS + tilts * engine::recipe::kTiltS; }
  static GuideMove at(double seconds, int rounds, int tilts, int sense = 1);
};

// Where the camera stands before a board that is drawn with these half sides: what it does there, in the drawing's lengths and true to the board. The board itself is
// drawn nearer than `far`, or the camera and the board would be too small to see.
struct Stand {
  Stand(const engine::GuidePlace& place, double half_wide, double half_high);
  double far = 0;                 // from the camera to the board
  double circle = 0;              // the radius of what the view's middle draws on it
  double sees_x = 0, sees_y = 0;  // half of what the picture shows there
  double push = 0;                // to each side of the middle
  Turn turned(const GuideMove& m) const { return m.circling ? towards(m.x(), m.y()) : tilted(m.tilt); }
  Turn towards(double x, double y) const { return looking_at(circle * x, circle * y, far); }  // a point of the board, by the circle's radius
  static Turn tilted(double share) { return about(2, engine::recipe::kTiltDeg * M_PI / 180 * share); }
};

using Place = std::function<QPointF(const V&)>;  // where a point is drawn
// The camera from behind, 1.56 x 1 x 0.8 and a lens as long as 0.6.
void draw_camera(QPainter& g, const Place& on, const Eye& eye, const Turn& turn);
// The circle that the view's middle draws on the board, stronger where it has just been. `on`: a point of the board, by the circle's radius.
void draw_circle(QPainter& g, const std::function<QPointF(double, double)>& on, const GuideMove& now, double pen);

}  // namespace mscal::gui::rig
