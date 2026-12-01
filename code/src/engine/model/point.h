#pragma once

#include <cmath>
#include <cstdlib>
#include <utility>

namespace cr {

class Point {
public:
  Point(int x_ = 0, int y_ = 0) : x(x_), y(y_) {}

  int getX() const { return x; }
  void setX(int x_) { x = x_; }

  int getY() const { return y; }
  void setY(int y_) { y = y_; }

  double distance(const Point &point) const {
    if (x == point.x)
      return std::abs(y - point.y);
    if (y == point.y)
      return std::abs(x - point.x);
    if (std::abs(x - point.x) == std::abs(y - point.y))
      return 1.414 * std::abs(x - point.x);
    return std::sqrt(std::pow(x - point.x, 2) + std::pow(y - point.y, 2));
  }

  void swapXY() { std::swap(x, y); }

  void rotate90AntiClockWire() {
    int temp = y;
    y = x;
    x = -temp;
  }

  bool operator==(const Point &rhs) const { return x == rhs.x && y == rhs.y; }

  int x;
  int y;
};

class Box {
public:
  Box() : llx(0), urx(0), lly(0), ury(0) {}
  Box(int llx_, int urx_, int lly_, int ury_)
      : llx(llx_), urx(urx_), lly(lly_), ury(ury_) {}
  Box(const Point &p1, const Point &p2) {
    llx = std::min(p1.x, p2.x);
    urx = std::max(p1.x, p2.x);
    lly = std::min(p1.y, p2.y);
    ury = std::max(p1.y, p2.y);
  }

  int getWidth() const { return urx - llx; }
  int getHeight() const { return ury - lly; }

  void rotate90() {
    std::swap(llx, lly);
    std::swap(urx, ury);
  }

  void set(int llx_, int urx_, int lly_, int ury_) {
    llx = llx_;
    urx = urx_;
    lly = lly_;
    ury = ury_;
  }

  int llx;
  int urx;
  int lly;
  int ury;
};

} // namespace cr
