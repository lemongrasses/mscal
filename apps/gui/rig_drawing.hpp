#pragma once

// The rig as the small moving pictures draw it: the same camera in each (turn_picture.cpp, rig_tour.cpp). Parallel lines stay parallel.

#include <QPainter>
#include <QPointF>

#include <array>
#include <functional>

namespace mscal::gui::rig {

using V = std::array<double, 3>;  // the camera's axes: x right, y down, z the way it looks
double dot(const V& a, const V& b);
V turned(const V& p, int axis, double angle);  // [rad]

// Where one looks from: `into` is the way one looks, `right` and `down` are the picture's.
struct Eye {
  V into, right, down;
};
Eye from_front(double around, double above);   // [rad] the lens towards us
Eye from_behind(double around, double above);  // past the camera at what it looks at

// The IMU's axes, wherever they are drawn as such: seen from above between x and y, x to the lower left, y to the lower right, z up. A
// right-handed set, as the arrows printed on an IMU are. In lengths of an axis, x to the right and y down.
QPointF from_above(const V& p);

using Place = std::function<QPointF(const V&)>;  // where a point is drawn
// The camera, 1.56 x 1 x 0.8 and a lens as long as 0.6, turned about one of its axes.
void draw_camera(QPainter& g, const Place& on, const Eye& eye, int axis, double angle);

}  // namespace mscal::gui::rig
