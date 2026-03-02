/************************************************
Copyright(C), 2020, PerceptIn
**************************************************/

#pragma once

#include <cmath>

const double compare = 0.000001;

struct Velocity2D {
  double vel_x;  // unit: meter/s
  double vel_y;  // unit: meter/s
};

class Vector2D {
 public:
  Vector2D() : x(0), y(0) {}

  Vector2D(double _x, double _y) : x(_x), y(_y) {}

  Vector2D(const Vector2D &pt) : x(pt.x), y(pt.y) {}

  Vector2D &operator=(const Vector2D &pt) {
    x = pt.x;

    y = pt.y;

    return *this;
  }

  Vector2D operator+(const Vector2D &pt) {
    Vector2D result;
    result.x = pt.x + x;
    result.y = pt.y + y;
    return result;
  }

  Vector2D operator-(const Vector2D &pt) const {
    Vector2D result;
    result.x = x - pt.x;
    result.y = y - pt.y;
    return result;
  }

  Vector2D operator*(const double k) {
    Vector2D result;
    result.x = k * x;
    result.y = k * y;
    return result;
  }

  Vector2D operator/(const double k) {
    Vector2D result;
    result.x = x / k;
    result.y = y / k;
    return result;
  }

  Vector2D &operator+=(const Vector2D &pt) {
    x = pt.x + x;
    y = pt.y + y;
    return *this;
  }

  Vector2D &operator-=(const Vector2D &pt) {
    x = x - pt.x;
    y = y - pt.y;
    return *this;
  }

  Vector2D &operator*=(const double k) {
    x = k * x;
    y = k * y;
    return *this;
  }

  Vector2D &operator/=(const double k) {
    x = x / k;
    y = y / k;
    return *this;
  }

  double operator[](const int index) {
    double value = 0;
    if (0 == index) {
      value = x;
    } else if (1 == index) {
      value = y;
    } else {
      throw("wrong index!!");
    }
    return value;
  }

 public:  // The compare part
  bool operator==(const Vector2D p) {
    bool result = false;
    if (std::abs(x - p.x) < compare && std::abs(y - p.y) < compare) {
      result = true;
    } else {
      result = false;
    }
    return result;
  }

  bool operator!=(const Vector2D p) {
    bool result = false;
    if (std::abs(x - p.x) < compare && std::abs(y - p.y) < compare) {
      result = false;
    } else {
      result = true;
    }
    return result;
  }

 public:
  bool operator<(Vector2D v) const {
    bool result = false;
    if (x < v.x) {
      result = true;
    } else {
      if (x == v.x && y < v.y) {
        result = true;
      } else {
        result = false;
      }
    }
    return result;
  }

 public:  // The data
  double x;
  double y;
};

typedef Vector2D Point2D;

inline Point2D RotatePoint2D(const Point2D pt, const double theta) {
  double x = cos(theta) * pt.x - sin(theta) * pt.y;

  double y = sin(theta) * pt.x + cos(theta) * pt.y;

  return Point2D(x, y);
}
